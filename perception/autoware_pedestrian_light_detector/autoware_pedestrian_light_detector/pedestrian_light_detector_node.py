# Copyright 2024 azzamwildan462
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Fase 2 pedestrian-light detector — map-based ROI projector + multi-camera.

Fase 1 paths (roi_source=full|static) tidak berubah.
Fase 2 menambah roi_source=map yang:
  - Mem-parse pedestrian lights dari lanelet2 OSM map (tf_pedestrian=true).
  - Men-subscribe camera_info semua kamera (ringan, lazily saat enable).
  - Memilih kamera + ROI via proyeksi tf2: kamera terdekat yang melihat lampu.
  - Hanya men-subscribe image_raw SATU kamera (yang terpilih) untuk hemat BW.
  - Menggambar bbox proyeksi pada debug image.

debug_all_cameras — rate-limited path (debug_rate_hz, default 2 Hz):
  - Callback image_raw HANYA menyimpan raw Image msg (TANPA cv_bridge decode).
  - Decode + draw + publish dilakukan oleh timer lambat (_debug_timer) pada
    debug_rate_hz. Ini membatasi kerja berat ke debug_rate_hz × num_cameras
    (mis. 2 × 4 = 8 decode/s) alih-alih camera_rate × num_cameras.
  - Frame yang stamp-nya belum berubah sejak terakhir di-publish dilewati.

Publishes:
  /perception/road_crossing/pedestrian_light  (PedestrianLightState)
  ~/debug/image                               (Image, opsional — alias kamera aktif)
  ~/debug/<camera>/image                      (Image per kamera, jika debug_all_cameras=true)

Service:
  /perception/road_crossing/pedestrian_light_detector/enable (SetBool)
"""

import collections

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.exceptions import InvalidHandle
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, CameraInfo, PointCloud2, RegionOfInterest
from std_msgs.msg import Float32
from std_srvs.srv import SetBool

from autoware_road_crossing_msgs.msg import PedestrianLightState, PedestrianLightTarget

try:
    from tier4_perception_msgs.msg import (
        TrafficLightRoiArray,
        TrafficLightRoi,
        TrafficLightArray,
        DetectedObjectsWithFeature,
    )
    _TIER4_MSGS_AVAILABLE = True
except ImportError:
    _TIER4_MSGS_AVAILABLE = False

try:
    from cv_bridge import CvBridge, CvBridgeError
    _CV_BRIDGE_AVAILABLE = True
except ImportError:
    _CV_BRIDGE_AVAILABLE = False

try:
    import tf2_ros
    _TF2_AVAILABLE = True
except ImportError:
    _TF2_AVAILABLE = False

from autoware_pedestrian_light_detector.classifiers import make_classifier, geometric_gate
from autoware_pedestrian_light_detector import roi_refine
from autoware_pedestrian_light_detector import ae_feed
from autoware_pedestrian_light_detector import lidar_check
from autoware_pedestrian_light_detector import lens
from autoware_pedestrian_light_detector import color_check
from autoware_pedestrian_light_detector.roi_projector import (
    parse_tf_pedestrian_lights,
    project_point,
    light_roi_in_camera,
    CameraLiveness,
    select_sticky,
    CameraState,
)

# State constants — sama persis dengan msg constants.
STATE_NONE = 0
STATE_RED = 1
STATE_GREEN = 2
STATE_COUNTDOWN_GREEN = 3
STATE_COUNTDOWN_BLANK = 4

_STATE_NAMES = {
    STATE_NONE: 'NONE',
    STATE_RED: 'RED',
    STATE_GREEN: 'GREEN',
    STATE_COUNTDOWN_GREEN: 'COUNTDOWN_GREEN',
    STATE_COUNTDOWN_BLANK: 'COUNTDOWN_BLANK',
}


def _state_color(state: int) -> tuple:
    """
    Return BGR border color that reflects the committed detection state.

    GREEN(2) / COUNTDOWN_GREEN(3) -> green  (0, 255, 0)
    RED(1)                         -> red    (0, 0, 255)
    NONE(0) / COUNTDOWN_BLANK(4) / unknown -> blue (255, 0, 0)
    """
    if state in (STATE_GREEN, STATE_COUNTDOWN_GREEN):
        return (0, 255, 0)
    if state == STATE_RED:
        return (0, 0, 255)
    return (255, 0, 0)

# QoS sensor data: best-effort, volatile, depth 1 — cocok untuk image stream.
_SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

# QoS untuk camera_info: reliable, transient local depth 1
# (camera_info biasanya publish sekali atau jarang berubah)
_INFO_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def _calib_key(msg) -> tuple:
    """Isi camera_info yang menentukan CameraState (stamp diabaikan)."""
    return (tuple(msg.k), tuple(msg.d), msg.distortion_model, int(msg.width), int(msg.height),
            msg.header.frame_id)


class PedestrianLightDetectorNode(Node):
    """Pedestrian-light detector — Fase 1 HSV + Fase 2 map-based ROI projector."""

    def __init__(self):
        super().__init__('pedestrian_light_detector')

        # ---------- parameters: legacy (tetap ada, untuk mode 'force') ----------
        self.declare_parameter('start_enabled', False)
        self.declare_parameter('force_state', STATE_GREEN)
        self.declare_parameter('force_confidence', 0.9)
        self.declare_parameter('publish_rate_hz', 10.0)

        # ---------- parameters: Fase 1 ----------
        self.declare_parameter('backend', 'hsv')
        self.declare_parameter('camera_topic', '/camera/front/image_raw')
        self.declare_parameter('roi_source', 'map')
        # static_roi: [x, y, w, h] — fraksi (<=1.0) atau piksel (>1.0)
        self.declare_parameter('static_roi', [0.25, 0.0, 0.5, 0.5])
        # HSV params
        self.declare_parameter('red_hue_lo_max', 10)
        self.declare_parameter('red_hue_hi_min', 170)
        self.declare_parameter('green_hue_lo', 40)
        self.declare_parameter('green_hue_hi', 90)
        self.declare_parameter('s_min', 80)
        self.declare_parameter('v_min', 80)
        self.declare_parameter('min_area', 20)
        # Gambar kamera lebih tua dari ini (dihitung dari waktu DITERIMA, bukan stamp kamera)
        # dianggap kamera mati → publish NONE, jangan klasifikasi ulang gambar lama.
        self.declare_parameter('max_image_age_sec', 0.5)
        # Anti-flicker
        self.declare_parameter('stable_frames', 3)
        self.declare_parameter('min_confidence', 0.0)
        # Debug image
        self.declare_parameter('enable_debug_image', True)

        # ---------- parameters: Fase 2 (map-based ROI) ----------
        # map_path: path ke file lanelet2 OSM
        self.declare_parameter(
            'map_path',
            '/home/ubuntu/sim_ws/maps/map1/lanelet2_map.osm',
        )
        # cameras: daftar nama kamera yang dimonitor
        self.declare_parameter('cameras', ['front', 'left', 'rear', 'right'])
        # roi_margin_px: margin piksel perluasan bbox proyeksi (padded bbox)
        self.declare_parameter('roi_margin_px', 40)

        # ---------- parameters: Geometric gate (anti-false-positive) ----------
        # light_radius_m: radius fisik muka lampu pejalan kaki dalam meter.
        # Dipakai untuk menghitung tight_bbox (kotak ketat proyeksi lampu) dari depth.
        # Lampu pejalan kaki khas di Indonesia: ~0.15–0.20 m.
        # Turunkan jika tight_bbox terlalu lebar (lampu kecil); naikkan jika terpotong.
        self.declare_parameter('light_radius_m', 0.15)

        # geom_gate_enabled: aktifkan/matikan geometric gate.
        # True (default) = blob warna HARUS lolos validasi geometris untuk diterima.
        # False = perilaku lama (tanpa gate) — hanya untuk fallback/debug.
        self.declare_parameter('geom_gate_enabled', True)

        # geom_require_centroid: jika True, centroid blob terbesar HARUS berada
        # di dalam tight_bbox. Bus melintas punya centroid jauh dari titik lampu.
        # False = hanya cek fraksi ukuran (lebih longgar).
        self.declare_parameter('geom_require_centroid', True)

        # geom_max_blob_fraction: fraksi maksimum luas tight_bbox yang boleh
        # ditempati blob (relatif terhadap luas tight_bbox).
        # Bus/kendaraan hijau mengisi > 0.75 dari kotak → ditolak.
        # Lampu pejalan kaki bulat mengisi ~0.1–0.5 tergantung jarak.
        # Naikkan jika lampu jauh dan kecil (fraksi rendah) tapi tetap ditolak.
        self.declare_parameter('geom_max_blob_fraction', 0.75)

        # geom_min_blob_fraction: fraksi minimum luas tight_bbox yang harus
        # ditempati blob agar deteksi dianggap valid.
        # Di bawah nilai ini dianggap noise di tepi kotak — bukan lampu asli.
        # 0.0 = tidak ada syarat minimum (classifier min_area sudah cukup).
        self.declare_parameter('geom_min_blob_fraction', 0.02)

        # tight_box_height_scale: skala tinggi tight-box utk lampu figur 2-lamp
        # [merah atas/hijau bawah]; pakai 2.0 biar nutupin dua-duanya; kalau way
        # punya tag height [meter], itu yg dipakai dan scale diabaikan.
        # Nilai di bawah 1.0 diabaikan (di-clamp ke 1.0).
        self.declare_parameter('tight_box_height_scale', 2.0)
        # Ganti kamera hanya kalau kamera lain lebih dekat ke sumbu lebih dari ini (derajat);
        # tag peta 'pedestrian_light_camera' pada way lampu mematok kamera sepenuhnya.
        self.declare_parameter('camera_switch_hysteresis_deg', 15.0)
        # Kamera yang camera_info-nya (dikirim driver bersama tiap frame) tidak datang selama ini
        # dianggap mati dan tidak boleh dipilih -> lampu dibaca dari kamera lain yang melihatnya.
        # <= 0 = filter mati.
        self.declare_parameter('camera_alive_timeout_sec', 2.0)
        # Kamera yang tadi mati baru boleh dipilih lagi setelah datanya datang terus selama ini.
        self.declare_parameter('camera_revive_sec', 0.5)
        # Kamera "lengket" (roi_projector.select_sticky): pindah ke kamera lain yang melihat lampu
        # kalau hasilnya NONE selama >= ini SAMBIL robot bergerak (> camera_switch_min_speed_mps).
        # Robot diam: tidak pernah pindah karena NONE (kamera ditutup = NONE, bukan ganti kamera).
        self.declare_parameter('camera_switch_none_sec', 1.5)
        self.declare_parameter('camera_switch_min_speed_mps', 0.05)
        self.declare_parameter('odometry_topic', '/localization/kinematic_state')
        # ---------- leopard_cam_driver software AE (lihat ae_feed.py) ----------
        # Kamera yang diklasifikasi dibaca dari /camera/<cam>/<camera_image_suffix>.
        # "ae/image_raw" = salinan AE driver (ukuran + stamp sama dgn image_raw);
        # "image_raw" = perilaku lama. Probe ukuran & debug_all_cameras tetap image_raw
        # (supaya driver tidak memproses AE di semua kamera).
        self.declare_parameter('camera_image_suffix', 'ae/image_raw')
        # Topik itu diam selama ini [s] -> pindah ke fallback utk kamera itu sampai disable.
        self.declare_parameter('camera_image_fallback_suffix', 'image_raw')
        self.declare_parameter('camera_image_fallback_sec', 3.0)
        # Kirim kotak padded (yang berwarna di debug image) kamera aktif ke driver sebagai
        # ROI AE: /camera/<cam>/<ae_roi_topic_suffix>. Width 0 = tidak ada target.
        self.declare_parameter('ae_roi_enable', True)
        self.declare_parameter('ae_roi_topic_suffix', 'ae/roi')
        # ---------- lidar check (lihat lidar_check.py) ----------
        # Titik lidar di dalam kotak yang diklasifikasi (tidak di belakang lampu) -> map; jarak
        # xy TERKECIL ke linestring lampu > max_dist -> kotak itu menunjukkan benda lain (orang
        # baju hijau di depan kamera) -> hasil classifier frame itu = NONE (merah & hijau).
        # Titik < min_points: tidak bisa menilai -> diterima. Hanya jalur fullframe.
        # Proyeksi lampu (ROI) + lidar check memakai distorsi lensa camera_info.D (plumb_bob),
        # karena yang dicrop adalah gambar RAW terdistorsi. false = pinhole K saja (perilaku lama).
        self.declare_parameter('use_lens_distortion', True)
        self.declare_parameter('lidar_check_enable', True)
        self.declare_parameter('lidar_check_topic', '/perception/obstacle_segmentation/pointcloud')
        self.declare_parameter('lidar_check_max_dist_m', 5.0)
        self.declare_parameter('lidar_check_behind_margin_m', 1.0)
        self.declare_parameter('lidar_check_min_points', 3)
        self.declare_parameter('lidar_check_cloud_timeout_sec', 0.5)
        # Colour check of the lamp's top window (color_check.py): under glare the CNN reads a
        # green lamp as RED; when the check has an opinion (red man clearly lit / clearly not)
        # it overrides the classifier's RED/GREEN.  Off by default.
        self.declare_parameter('color_check_enable', False)
        self.declare_parameter('color_check_red_min', 80.0)
        self.declare_parameter('color_check_red_sat_min', 72.0)
        self.declare_parameter('color_check_green_max', 65.0)
        self.declare_parameter('color_check_green_sat_max', 70.0)
        self.declare_parameter('color_check_min_box_h', 8)
        self.declare_parameter('color_check_use_max', False)
        self.declare_parameter('color_check_min_aspect', 0.0)
        # 2026-11-23 safe override (color_check.override_safe): a classifier result with conf >=
        # keep_conf is never changed; an unsure RED the check calls 'green' becomes NONE (GREEN
        # only with color_check_red_to_green).  keep_conf > 1 + red_to_green = the old override.
        self.declare_parameter('color_check_keep_conf', 0.9)
        self.declare_parameter('color_check_red_to_green', False)

        # ---------- parameters: Autoware backend (backend='autoware') ----------
        # autoware_light_id: traffic_light_id yang dikirim ke classifier dan
        # dipakai sebagai pengenal dalam TrafficLightRoiArray.
        self.declare_parameter('autoware_light_id', 9001)
        # autoware_result_timeout_sec: usia maksimum cache classifier sebelum
        # dianggap basi dan STATE_NONE dikembalikan.
        self.declare_parameter('autoware_result_timeout_sec', 1.0)
        # Topic names — node-relative (akan menjadi ~/clf/...)
        self.declare_parameter('autoware_image_topic', '~/clf/image')
        self.declare_parameter('autoware_rois_topic', '~/clf/rois')
        self.declare_parameter('autoware_signals_topic', '~/clf/traffic_signals')
        # autoware_fine_detector: true = ~/clf/rois membawa ROI KASAR (area cari longgar) untuk
        # autoware_traffic_light_fine_detector (YOLOX); fine detector mencari bbox lampu di
        # dalamnya dan classifier mengklasifikasi bbox itu (classifier input/rois di-remap ke
        # output fine detector di launch). false = ~/clf/rois langsung ke classifier (lama).
        self.declare_parameter('autoware_fine_detector', False)
        self.declare_parameter('autoware_expect_rois_topic', '~/fine/expect_rois')
        # ROI kasar = tight bbox (proyeksi peta) + margin ini [px] tiap sisi: toleransi error
        # kalibrasi/proyeksi.  Fine detector butuh konteks di sekitar lampu.
        self.declare_parameter('autoware_rough_margin_px', 20)
        # Ukuran fisik housing lampu [m] untuk expect ROI.  Fine detector menggeser expect ROI
        # ke tiap deteksi dan memilih yang weighted-IoU-nya terbesar, jadi yang dipakai hanya
        # UKURANNYA (bukan posisinya): deteksi seukuran housing menang atas objek lain.
        self.declare_parameter('autoware_expect_width_m', 0.35)
        self.declare_parameter('autoware_expect_height_m', 0.9)
        # Output fine detector (bbox ketat) masuk ke node ini, lalu diteruskan ke classifier lewat
        # autoware_final_rois_topic.  Kalau fine detector miss satu frame (lampu kecil -> skor
        # YOLOX rendah), bbox terakhir dipakai ulang selama autoware_fine_hold_sec, asal masih di
        # dalam ROI kasar sekarang.  Lampu statis + robot diam menunggu -> bbox itu masih valid.
        # 0 = tanpa hold (miss langsung jadi UNKNOWN di classifier).
        self.declare_parameter('autoware_fine_rois_topic', '~/fine/rois')
        self.declare_parameter('autoware_final_rois_topic', '~/clf/final_rois')
        self.declare_parameter('autoware_fine_hold_sec', 1.0)
        # autoware_roi_refiner: cara mendapat bbox ketat lampu untuk classifier.
        #   'fullframe' -> YOLOX full-frame (tensorrt_yolox, model sama dgn tools/ped_tl_test)
        #                  di-AND dengan ROI kasar peta (roi_refine.py); miss -> hold -> kotak peta.
        #   'fine'      -> autoware_traffic_light_fine_detector (YOLOX pada crop ROI kasar).
        #   'none'      -> tight bbox peta langsung ke classifier.
        #   ''          -> ikut autoware_fine_detector lama ('fine' kalau true, 'none' kalau false).
        # Evaluasi rosbag 2026-10-17 (senja, lampu ~6x11 px): fine ~0% bbox, fullframe 72%.
        self.declare_parameter('autoware_roi_refiner', '')
        self.declare_parameter('autoware_ff_objects_topic', '~/ff/objects')
        # Filter deteksi full-frame (lihat roi_refine.select_detection)
        self.declare_parameter('autoware_ff_min_aspect', 1.0)
        # false: deteksi YOLOX cukup PUSATNYA di ROI kasar (toleransi error extrinsic/lokalisasi)
        self.declare_parameter('autoware_ff_require_full_inside', True)
        # true: hanya deteksi YOLOX berkelas PEDESTRIAN (lampu pejalan kaki) yang dipakai. Butuh
        # label file yang mempertahankan kelas (config/road_crossing/ped_yolox_labels.txt:
        # BACKGROUND, CAR, PEDESTRIAN); dengan label lama semua jadi UNKNOWN -> set false.
        self.declare_parameter('autoware_ff_pedestrian_class_only', True)
        # Gambar + ROI ke YOLOX/classifier maks segini [Hz]; state tetap publish_rate_hz dari
        # hasil terakhir. 0 = tiap tick publish.
        self.declare_parameter('autoware_clf_rate_hz', 0.0)
        # fullframe / fine: YOLOX box grown by this many px per side before the classifier (roi_refine.
        # pad_box: TensorRT boxes are ~1 px tighter than the ONNX reference, enough to turn a
        # small green lamp UNKNOWN).  Lidar / colour check keep the unpadded box.
        self.declare_parameter('autoware_clf_box_pad_px', 2)
        # Then grown by [left, top, right, bottom] px (roi_refine.grow_box). [0, 0, 1, 1] with
        # pad 0 = the reference crop of traffic_light_infer.py (TensorRT box is 1 px short).
        self.declare_parameter('autoware_clf_box_grow_px', [0, 0, 0, 0])
        # fine: search ROI of this fixed size [w, h] at a 640 px wide image (scaled with the
        # width), centred on the projected light and shifted inside the image, as the d3 model
        # was evaluated (traffic_light_infer.py --roi --roi-size 120,96). [0, 0] = old behaviour
        # (map box + autoware_rough_margin_px).
        self.declare_parameter('autoware_rough_size_px', [0, 0])
        # GREEN below this classifier confidence -> NONE (d3 note: --green-min-conf 0.85 makes
        # red->green 0 on Mapillary while real greens pass). 0 = off.
        self.declare_parameter('autoware_green_min_confidence', 0.0)
        # Output = majority (> half) of the last N classifier results, else NONE. 1 = off.
        self.declare_parameter('autoware_majority_window', 1)
        self.declare_parameter('autoware_ff_min_h_ratio', 0.3)
        self.declare_parameter('autoware_ff_max_h_ratio', 3.0)
        # Kotak fallback peta = expect box (ukuran housing) x skala ini
        self.declare_parameter('autoware_fallback_scale_w', 2.0)
        self.declare_parameter('autoware_fallback_scale_h', 2.0)
        # Hasil classifier dengan confidence di bawah ini dianggap NONE.  Frame transisi saat
        # lampu kedip padam terbaca RED/GREEN dgn conf 0.45-0.61 (rosbag 2026-10-17).
        self.declare_parameter('autoware_min_confidence', 0.7)

        # debug_all_cameras: publish debug image SEMUA kamera saat roi_source=map.
        # Sekarang AMAN karena di-rate-limit oleh debug_rate_hz.
        # Set false di produksi untuk benar-benar mematikan overhead.
        self.declare_parameter('debug_all_cameras', True)
        # debug_rate_hz: frekuensi timer debug lambat untuk all-camera path.
        # Naikkan untuk lebih real-time tapi lebih berat (decode+draw per kamera).
        # All-camera debug emang berat — matiin debug_all_cameras buat produksi.
        self.declare_parameter('debug_rate_hz', 2.0)
        # debug_downscale: faktor skala output debug image (0 < nilai <= 1.0).
        # Mis. 0.5 = setengah resolusi sebelum dipublish — potong bandwidth render.
        # 1.0 = tidak di-resize (default).
        self.declare_parameter('debug_downscale', 1.0)

        # --- baca semua params ---
        self._start_enabled = self.get_parameter('start_enabled').value
        self._force_state = int(self.get_parameter('force_state').value)
        self._force_confidence = float(self.get_parameter('force_confidence').value)
        self._publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)

        self._backend = str(self.get_parameter('backend').value)
        self._camera_topic = str(self.get_parameter('camera_topic').value)
        self._roi_source = str(self.get_parameter('roi_source').value)
        self._static_roi = list(self.get_parameter('static_roi').value)

        hsv_params = {
            'red_hue_lo_max': self.get_parameter('red_hue_lo_max').value,
            'red_hue_hi_min': self.get_parameter('red_hue_hi_min').value,
            'green_hue_lo': self.get_parameter('green_hue_lo').value,
            'green_hue_hi': self.get_parameter('green_hue_hi').value,
            's_min': self.get_parameter('s_min').value,
            'v_min': self.get_parameter('v_min').value,
            'min_area': self.get_parameter('min_area').value,
        }

        # Autoware backend params — masuk ke params dict yang sama yang dikirim ke factory
        self._autoware_light_id = int(self.get_parameter('autoware_light_id').value)
        _autoware_result_timeout_sec = float(
            self.get_parameter('autoware_result_timeout_sec').value
        )
        self._autoware_image_topic = str(self.get_parameter('autoware_image_topic').value)
        self._autoware_rois_topic = str(self.get_parameter('autoware_rois_topic').value)
        self._autoware_signals_topic = str(
            self.get_parameter('autoware_signals_topic').value
        )
        self._autoware_fine_detector = bool(self.get_parameter('autoware_fine_detector').value)
        self._autoware_expect_rois_topic = str(
            self.get_parameter('autoware_expect_rois_topic').value)
        self._autoware_rough_margin_px = max(
            0, int(self.get_parameter('autoware_rough_margin_px').value))
        self._autoware_expect_width_m = float(self.get_parameter('autoware_expect_width_m').value)
        self._autoware_expect_height_m = float(
            self.get_parameter('autoware_expect_height_m').value)
        self._autoware_fine_rois_topic = str(self.get_parameter('autoware_fine_rois_topic').value)
        self._autoware_final_rois_topic = str(
            self.get_parameter('autoware_final_rois_topic').value)
        self._autoware_fine_hold_sec = max(
            0.0, float(self.get_parameter('autoware_fine_hold_sec').value))
        refiner = str(self.get_parameter('autoware_roi_refiner').value).strip().lower()
        if refiner == '':
            refiner = 'fine' if self._autoware_fine_detector else 'none'
        if refiner not in ('fullframe', 'fine', 'none'):
            self.get_logger().error(
                f"autoware_roi_refiner='{refiner}' tidak dikenal -> 'none'")
            refiner = 'none'
        self._roi_refiner = refiner
        # fine path lama memakai flag ini di banyak tempat
        self._autoware_fine_detector = (refiner == 'fine')
        self._autoware_ff_objects_topic = str(
            self.get_parameter('autoware_ff_objects_topic').value)
        self._ff_min_aspect = float(self.get_parameter('autoware_ff_min_aspect').value)
        self._ff_require_full_inside = bool(
            self.get_parameter('autoware_ff_require_full_inside').value)
        self._ff_ped_only = bool(self.get_parameter('autoware_ff_pedestrian_class_only').value)
        self._clf_box_pad = int(self.get_parameter('autoware_clf_box_pad_px').value)
        self._clf_img_wh = None   # (w, h) of the last image sent to YOLOX / classifier
        self._clf_box_grow = [int(v) for v in self.get_parameter('autoware_clf_box_grow_px').value]
        self._rough_size = [int(v) for v in self.get_parameter('autoware_rough_size_px').value]
        self._green_min_conf = float(self.get_parameter('autoware_green_min_confidence').value)
        self._majority_window = max(1, int(self.get_parameter('autoware_majority_window').value))
        self._clf_state_hist = collections.deque(maxlen=self._majority_window)
        self._clf_rate_hz = float(self.get_parameter('autoware_clf_rate_hz').value)
        self._clf_last_send = None      # waktu [s] terakhir gambar dikirim ke YOLOX/classifier
        self._clf_last_stamp = None     # stamp gambar terakhir yang dikirim
        self._ff_min_h_ratio = float(self.get_parameter('autoware_ff_min_h_ratio').value)
        self._ff_max_h_ratio = float(self.get_parameter('autoware_ff_max_h_ratio').value)
        self._fallback_scale_w = float(self.get_parameter('autoware_fallback_scale_w').value)
        self._fallback_scale_h = float(self.get_parameter('autoware_fallback_scale_h').value)
        self._autoware_min_confidence = float(
            self.get_parameter('autoware_min_confidence').value)

        # Gabung params agar AutowareClassifier mendapat result_timeout_sec
        classifier_params = dict(hsv_params)
        classifier_params['result_timeout_sec'] = _autoware_result_timeout_sec

        self._stable_frames = max(1, int(self.get_parameter('stable_frames').value))
        self._max_image_age_sec = float(self.get_parameter('max_image_age_sec').value)
        self._camera_alive_timeout_sec = float(
            self.get_parameter('camera_alive_timeout_sec').value)
        self._liveness = CameraLiveness(
            self._camera_alive_timeout_sec, float(self.get_parameter('camera_revive_sec').value))
        self._dead_cams = frozenset()   # kamera yang terakhir dilaporkan mati (log saat berubah)
        self._switch_none_sec = float(self.get_parameter('camera_switch_none_sec').value)
        self._switch_min_speed = float(self.get_parameter('camera_switch_min_speed_mps').value)
        self._none_since = None         # waktu [s] state yang dipublish mulai NONE
        self._speed = None              # (|v| m/s, waktu terima [s]) dari odometry
        # camera_info di callback group sendiri (executor multi-thread di main()): tidak tertahan
        # oleh callback gambar yang berat (2026-11-16: jeda ~1.5 s di kamera tidak aktif).
        self._info_cb_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(
            Odometry, str(self.get_parameter('odometry_topic').value), self._on_odom, _SENSOR_QOS)
        self._min_confidence = float(self.get_parameter('min_confidence').value)
        self._enable_debug_image = bool(self.get_parameter('enable_debug_image').value)

        self._map_path = str(self.get_parameter('map_path').value)
        self._camera_names = list(self.get_parameter('cameras').value)
        self._roi_margin_px = int(self.get_parameter('roi_margin_px').value)
        self._debug_all_cameras = bool(self.get_parameter('debug_all_cameras').value)
        self._debug_rate_hz = float(self.get_parameter('debug_rate_hz').value)
        self._debug_downscale = float(self.get_parameter('debug_downscale').value)

        # Geometric gate params — dikumpulkan ke satu dict untuk diteruskan ke gate
        self._light_radius_m = float(self.get_parameter('light_radius_m').value)
        self._geom_params = {
            'geom_gate_enabled':     bool(self.get_parameter('geom_gate_enabled').value),
            'geom_require_centroid': bool(self.get_parameter('geom_require_centroid').value),
            'geom_max_blob_fraction': float(self.get_parameter('geom_max_blob_fraction').value),
            'geom_min_blob_fraction': float(self.get_parameter('geom_min_blob_fraction').value),
        }

        # tight_box_height_scale: pengali tinggi tight-box utk lampu 2-lamp
        # (merah atas / hijau bawah). Kalau way punya tag OSM 'height', scale ini
        # diabaikan dan tinggi fisik fixture dipakai langsung.
        _raw_scale = float(self.get_parameter('tight_box_height_scale').value)
        self._tight_box_height_scale = max(1.0, _raw_scale)

        # Clamp debug_downscale ke range valid
        if self._debug_downscale <= 0.0 or self._debug_downscale > 1.0:
            self.get_logger().warn(
                f'debug_downscale={self._debug_downscale} tidak valid; reset ke 1.0'
            )
            self._debug_downscale = 1.0

        # --- inisialisasi classifier ---
        self._classifier = None
        if self._backend != 'force':
            try:
                self._classifier = make_classifier(self._backend, classifier_params)
                self.get_logger().info(
                    f'Classifier backend={self._backend!r} berhasil dibuat.'
                )
            except Exception as e:
                self.get_logger().error(
                    f'Gagal membuat classifier backend={self._backend!r}: {e}. '
                    'Fallback ke mode force.'
                )
                self._backend = 'force'

        # --- cv_bridge ---
        if _CV_BRIDGE_AVAILABLE:
            self._bridge = CvBridge()
        else:
            self._bridge = None
            if self._backend != 'force':
                self.get_logger().error(
                    'cv_bridge tidak tersedia! Fallback ke mode force.'
                )
                self._backend = 'force'

        # ---------- tf2 buffer + listener (dibuat sekarang, selalu aktif) ----------
        self._tf_buffer = None
        self._tf_listener = None
        if _TF2_AVAILABLE and self._roi_source == 'map':
            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(
                self._tf_buffer, self
            )
            self.get_logger().info('tf2 Buffer + TransformListener dibuat untuk mode map.')

        # ---------- Fase 2: parse peta pedestrian lights (sekali, cached) ----------
        self._lights = []
        if self._roi_source == 'map':
            self._parse_map()

        # ---------- publisher utama (absolut) ----------
        # 2026-11-17: with pedestrian_light_arbiter (operator override) the detector publishes
        # to .../pedestrian_light_auto and the arbiter forwards it to the FSM's topic.
        self._pub = self.create_publisher(
            PedestrianLightState,
            self.declare_parameter(
                'output_topic', '/perception/road_crossing/pedestrian_light').value,
            10,
        )
        # Posisi horizontal pusat ROI lampu terhadap tengah gambar kamera terpilih:
        # (cx - w/2) / (w/2), -1 = tepi kiri, 0 = tengah, +1 = tepi kanan.  Hanya dipublish
        # saat ada ROI; FSM memutar body ke lampu kalau ROI terlalu ke pinggir.
        self._roi_offset_pub = self.create_publisher(
            Float32,
            '/perception/road_crossing/pedestrian_light_roi_offset',
            10,
        )

        # ---------- publisher debug image (relatif ke namespace node) ----------
        self._debug_pub = self.create_publisher(
            Image,
            '~/debug/image',
            1,
        )
        # Per-camera debug publishers (~/debug/<cam>/image) — dibuat saat startup,
        # karena publisher ROS2 ringan bahkan tanpa subscriber.
        # Key: cam_name, Value: Publisher
        self._debug_cam_pubs: dict = {}
        for _cam_n in self._camera_names:
            self._debug_cam_pubs[_cam_n] = self.create_publisher(
                Image,
                f'~/debug/{_cam_n}/image',
                1,
            )

        # ---------- Autoware backend: publishers + subscriber ----------
        # Dibuat unconditionally agar topic muncul di `ros2 topic list` dari awal,
        # tapi data hanya dipublish saat backend='autoware' aktif.
        self._clf_image_pub = None
        self._clf_rois_pub = None
        self._fine_expect_pub = None
        self._fine_rois_sub = None
        self._final_rois_pub = None
        self._ff_objects_sub = None
        # fullframe: per stamp gambar -> (rough, center, expect_wh, img_wh) menunggu deteksi
        self._ff_pending = collections.OrderedDict()
        self._ff_hold = roi_refine.DetectionHold(self._autoware_fine_hold_sec)
        self._ff_source_count = collections.Counter()
        # Hold bbox fine detector: (x, y, w, h) terakhir yang terdeteksi + kapan (node clock)
        self._fine_last_box = None
        self._fine_last_time = None
        # ROI kasar terakhir yang dikirim ke fine detector (x1, y1, x2, y2)
        self._fine_last_rough = None
        self._clf_signals_sub = None
        # Simpan raw Image msg terakhir dari kamera aktif (untuk di-republish ke clf/image)
        self._last_raw_image = None
        # Kapan gambar terakhir diterima (node clock) — untuk cek kamera macet.
        self._last_image_rx_time = None

        if self._backend == 'autoware':
            if not _TIER4_MSGS_AVAILABLE:
                self.get_logger().error(
                    'tier4_perception_msgs tidak tersedia! '
                    'Backend autoware tidak dapat berfungsi. Fallback ke force.'
                )
                self._backend = 'force'
            else:
                self._clf_image_pub = self.create_publisher(
                    Image,
                    self._autoware_image_topic,
                    _SENSOR_QOS,
                )
                # rois pub HARUS RELIABLE: classifier roi_sub pakai rclcpp::QoS{1}
                # (reliable). Kalau best_effort → QoS incompatible → "No messages will
                # be sent" → classifier ga pernah dapat ROI → traffic_signals diam.
                # _INFO_QOS = reliable, volatile, depth 1 → match persis roi_sub classifier.
                self._clf_rois_pub = self.create_publisher(
                    TrafficLightRoiArray,
                    self._autoware_rois_topic,
                    _INFO_QOS,
                )
                self._clf_signals_sub = self.create_subscription(
                    TrafficLightArray,
                    self._autoware_signals_topic,
                    self._on_clf_signals,
                    _SENSOR_QOS,
                )
                if self._autoware_fine_detector:
                    # Fine detector expect_roi_sub juga rclcpp::QoS{1} (reliable).
                    self._fine_expect_pub = self.create_publisher(
                        TrafficLightRoiArray,
                        self._autoware_expect_rois_topic,
                        _INFO_QOS,
                    )
                    # fine detector output_roi_pub = QoS 1 reliable; classifier roi_sub juga.
                    self._fine_rois_sub = self.create_subscription(
                        TrafficLightRoiArray,
                        self._autoware_fine_rois_topic,
                        self._on_fine_rois,
                        _INFO_QOS,
                    )
                    self._final_rois_pub = self.create_publisher(
                        TrafficLightRoiArray,
                        self._autoware_final_rois_topic,
                        _INFO_QOS,
                    )
                if self._roi_refiner == 'fullframe':
                    # tensorrt_yolox ~/out/objects = QoS 1 reliable.
                    self._ff_objects_sub = self.create_subscription(
                        DetectedObjectsWithFeature,
                        self._autoware_ff_objects_topic,
                        self._on_ff_objects,
                        _INFO_QOS,
                    )
                    self._final_rois_pub = self.create_publisher(
                        TrafficLightRoiArray,
                        self._autoware_final_rois_topic,
                        _INFO_QOS,
                    )
                self.get_logger().info(
                    f'[autoware backend] Topics: '
                    f'image={self._autoware_image_topic} '
                    f'rois={self._autoware_rois_topic} '
                    f'signals={self._autoware_signals_topic} '
                    + f'| roi_refiner={self._roi_refiner} '
                    + (f'(objects={self._autoware_ff_objects_topic} -> '
                       f'{self._autoware_final_rois_topic}, hold={self._autoware_fine_hold_sec}s, '
                       f'min_conf={self._autoware_min_confidence})'
                       if self._roi_refiner == 'fullframe' else
                       f'(rois=ROI kasar +{self._autoware_rough_margin_px}px, '
                       f'expect={self._autoware_expect_rois_topic})'
                       if self._roi_refiner == 'fine' else '')
                )

        # ---------- target light dari FSM (absolut) ----------
        # FSM mengumumkan lampu yang dipasangkan dengan crossing aktif (tag
        # forward_pedestrian_tf / reverse_pedestrian_tf).  Selama target sudah pernah
        # diterima, hanya lampu itu yang diproyeksikan/diklasifikasi — bukan lampu terdekat
        # di FOV, yang bisa milik crossing lain.  None = FSM belum publish (perilaku lama).
        self._target_light_ids = None
        self._target_light_sub = self.create_subscription(
            PedestrianLightTarget,
            '/planning/road_crossing/target_light',
            self._on_target_light,
            10,
        )

        # ---------- service server (absolut) ----------
        self._enable_srv = self.create_service(
            SetBool,
            '/perception/road_crossing/pedestrian_light_detector/enable',
            self._handle_enable,
        )

        # ---------- state lazy ----------
        self._timer = None
        self._debug_timer = None       # timer lambat khusus debug_all_cameras
        self._cam_sub = None           # Fase 1: satu kamera tetap
        self._enabled = False

        # Frame terakhir dari kamera aktif (untuk klasifikasi)
        self._last_frame = None        # np.ndarray BGR

        # Anti-flicker: deque raw states, committed state
        self._raw_state_buf = collections.deque(maxlen=self._stable_frames)
        self._committed_state = STATE_NONE
        self._committed_conf = 0.0

        # ---------- Fase 2: state multi-kamera ----------
        # Dict nama_kamera -> CameraState (diisi saat camera_info diterima)
        self._cam_states: dict = {}
        # Dict nama_kamera -> Subscription camera_info (lazy, saat enable)
        self._cam_info_subs: dict = {}
        # Dict nama_kamera -> CameraInfo terakhir (K/ukuran kalibrasi mentah, belum di-skala)
        self._cam_calib: dict = {}
        # Dict nama_kamera -> (w, h) image_raw yang BENAR-BENAR dipublish kamera.
        # Driver bisa videoscale (publish_width/height) tanpa menyesuaikan camera_info,
        # jadi K di-skala ke ukuran ini (sama seperti irisa_aw_ui_overlay_node).
        self._cam_img_size: dict = {}
        # Dict nama_kamera -> Subscription image_raw sementara untuk tahu ukuran image
        # (hanya kamera yang tidak di-subscribe debug_all_cameras); dihancurkan setelah dapat.
        self._size_probe_subs: dict = {}
        self._scale_warned: set = set()
        # Nama kamera aktif (yang image_raw-nya di-subscribe untuk klasifikasi)
        self._active_cam_name: str = ''
        # Subscription image_raw kamera aktif (Fase 2, untuk klasifikasi)
        self._active_image_sub = None
        # Gambar AE driver + fallback ke image_raw (ae_feed.py)
        self._image_source = ae_feed.ImageSourceFallback(
            str(self.get_parameter('camera_image_suffix').value),
            str(self.get_parameter('camera_image_fallback_suffix').value),
            float(self.get_parameter('camera_image_fallback_sec').value))
        self._active_image_suffix: str = ''
        # Selama fallback: dengar topik AE kamera itu, balik ke AE begitu hidup lagi.
        self._ae_probe_sub = None
        self._ae_probe_cam: str = ''
        # ROI AE ke driver: publisher per kamera, kamera yang terakhir dikirimi ROI non-nol
        self._ae_roi_enable = bool(self.get_parameter('ae_roi_enable').value)
        self._ae_roi_topic_suffix = str(self.get_parameter('ae_roi_topic_suffix').value)
        self._ae_roi_pubs: dict = {}
        self._ae_roi_cam: str = ''
        # Lidar check
        self._lidar_enable = bool(self.get_parameter('lidar_check_enable').value)
        self._lidar_topic = str(self.get_parameter('lidar_check_topic').value)
        self._lidar_max_dist = float(self.get_parameter('lidar_check_max_dist_m').value)
        self._lidar_behind = float(self.get_parameter('lidar_check_behind_margin_m').value)
        self._lidar_min_points = int(self.get_parameter('lidar_check_min_points').value)
        self._lidar_timeout = float(self.get_parameter('lidar_check_cloud_timeout_sec').value)
        self._lidar_sub = None
        self._lidar_msg = None          # PointCloud2 terakhir (diparse lazily)
        self._lidar_rx = None           # waktu terima [s]
        self._lidar_pts = None          # (N,3) hasil parse _lidar_msg
        self._lidar_pts_of = None       # msg yang sudah diparse
        self._lidar_rejected = collections.OrderedDict()  # stamp -> Verdict (frame ditolak)
        self._lidar_reject_count = 0    # per 100 frame, dilaporkan bersama sumber ROI
        self._color_check_enable = bool(self.get_parameter('color_check_enable').value)
        self._color_params = color_check.Params(
            red_min=float(self.get_parameter('color_check_red_min').value),
            red_sat_min=float(self.get_parameter('color_check_red_sat_min').value),
            green_max=float(self.get_parameter('color_check_green_max').value),
            green_sat_max=float(self.get_parameter('color_check_green_sat_max').value),
            min_box_h=int(self.get_parameter('color_check_min_box_h').value),
            use_max=bool(self.get_parameter('color_check_use_max').value),
            min_aspect=float(self.get_parameter('color_check_min_aspect').value))
        self._color_keep_conf = float(self.get_parameter('color_check_keep_conf').value)
        self._color_red_to_green = bool(self.get_parameter('color_check_red_to_green').value)
        self._clf_sent_imgs = collections.OrderedDict()   # stamp -> Image sent to classifier
        self._clf_final_boxes = collections.OrderedDict()  # stamp -> (x, y, w, h) classifier box
        self._color_count = collections.Counter()          # per 100 classifier results
        # ROI bbox terakhir dari proyeksi map — padded (x1,y1,x2,y2)
        self._map_roi_bbox = None
        # Tight bbox terakhir dari proyeksi map (x1,y1,x2,y2) dalam koordinat image
        # Dipakai geometric gate dan debug image
        self._map_tight_bbox = None
        # Light yang sedang dipilih
        self._active_light = None
        # Hasil terakhir geometric gate untuk debug image
        # (accepted: bool, reason: str, centroid_in_roi: tuple|None)
        self._last_gate_result = (True, 'init', None)

        # ---------- debug_all_cameras: raw msg buffer (TANPA decode) ----------
        # Dict nama_kamera -> Subscription image_raw (hanya saat debug_all_cameras=true)
        self._debug_image_subs: dict = {}
        # Dict nama_kamera -> Image msg RAW TERAKHIR (BUKAN BGR — decode lazy di timer)
        self._debug_raw: dict = {}
        # Dict nama_kamera -> builtin_interfaces.msg.Time stamp terakhir yang sudah
        # di-publish; dipakai untuk skip frame yang belum berubah.
        self._debug_last_stamp: dict = {}

        # Flag log-once untuk pesan roi_source=map fallback (Fase 1 path)
        self._map_roi_warned = False

        # camera_info of every camera: subscribed for the whole life of the node (light: one small
        # message per frame), never destroyed on disable -- see _stop_publishing.
        if self._roi_source == 'map' and self._backend != 'force':
            self._subscribe_all_camera_info()

        # ---------- start jika start_enabled ----------
        if self._start_enabled:
            self._start_publishing()

        state_name = _STATE_NAMES.get(self._force_state, str(self._force_state))
        self.get_logger().info(
            f'PedestrianLightDetectorNode ready | '
            f'backend={self._backend!r} '
            f'roi_source={self._roi_source!r} '
            f'start_enabled={self._start_enabled} '
            f'force_state={self._force_state}({state_name}) '
            f'rate={self._publish_rate_hz} Hz'
        )
        if self._roi_source == 'map':
            self.get_logger().info(
                f'[Fase 2] cameras={self._camera_names} '
                f'map_lights={len(self._lights)} '
                f'margin_px={self._roi_margin_px} '
                f'light_radius_m={self._light_radius_m} '
                f'tight_box_height_scale={self._tight_box_height_scale} '
                f'debug_all_cameras={self._debug_all_cameras} '
                f'debug_rate_hz={self._debug_rate_hz} '
                f'debug_downscale={self._debug_downscale}'
            )
            self.get_logger().info(
                f'[Geom Gate] '
                f'enabled={self._geom_params["geom_gate_enabled"]} '
                f'require_centroid={self._geom_params["geom_require_centroid"]} '
                f'max_blob_frac={self._geom_params["geom_max_blob_fraction"]} '
                f'min_blob_frac={self._geom_params["geom_min_blob_fraction"]}'
            )
            if self._debug_all_cameras:
                cam_topics = [
                    f'~/debug/{n}/image' for n in self._camera_names
                ]
                self.get_logger().info(
                    f'[Fase 2] debug_all_cameras ON — per-cam topics (rate-limited '
                    f'to {self._debug_rate_hz} Hz): '
                    + ', '.join(cam_topics)
                )

    # ------------------------------------------------------------------
    # Map parsing
    # ------------------------------------------------------------------

    def _parse_map(self):
        """Parse OSM map dan cache hasilnya ke self._lights."""
        try:
            self._lights = parse_tf_pedestrian_lights(self._map_path)
            self.get_logger().info(
                f'[Fase 2] Peta {self._map_path!r} parsed: '
                f'{len(self._lights)} pedestrian light(s) ditemukan.'
            )
            for lt in self._lights:
                self.get_logger().info(
                    f'  -> way {lt.way_id}: {len(lt.points)} node(s), '
                    f'midpoint=({lt.midpoint[0]:.2f}, {lt.midpoint[1]:.2f}, '
                    f'{lt.midpoint[2]:.2f})'
                )
        except Exception as e:
            self.get_logger().error(
                f'[Fase 2] Gagal parse map {self._map_path!r}: {e}. '
                'Mode map tidak akan berfungsi.'
            )
            self._lights = []

    # ------------------------------------------------------------------
    # Service callback
    # ------------------------------------------------------------------

    def _handle_enable(self, request, response):
        if request.data:
            if not self._enabled:
                self._start_publishing()
                self.get_logger().info('PedestrianLightDetector ENABLED')
            response.success = True
            response.message = 'pedestrian_light_detector enabled'
        else:
            if self._enabled:
                self._stop_publishing()
                self.get_logger().info('PedestrianLightDetector DISABLED')
            response.success = True
            response.message = 'pedestrian_light_detector disabled'
        return response

    # ------------------------------------------------------------------
    # Lazy start / stop
    # ------------------------------------------------------------------

    def _start_publishing(self):
        """Aktifkan timer publish dan buat subscriptions sesuai roi_source."""
        # Buat timer publish utama
        if self._timer is not None:
            self._timer.cancel()
        period = 1.0 / self._publish_rate_hz
        self._timer = self.create_timer(period, self._publish_cb)

        if self._backend == 'force':
            self._enabled = True
            return

        if self._roi_source == 'map':
            # Fase 2: subscribe camera_info semua kamera (ringan)
            self._subscribe_all_camera_info()
            # image_raw klasifikasi akan di-subscribe setelah kamera dipilih

            # Debug: jika debug_all_cameras aktif, subscribe image_raw semua kamera
            # (callback HANYA menyimpan raw msg — TANPA decode cv_bridge)
            # dan buat timer lambat khusus debug pada debug_rate_hz.
            if self._debug_all_cameras and self._enable_debug_image:
                self._subscribe_all_debug_images()
                self._start_debug_timer()
            # Ukuran image_raw tiap kamera (untuk skala K) — kamera yang belum di-subscribe.
            self._subscribe_size_probes()
            self._create_ae_roi_pubs()
            if self._lidar_enable and self._lidar_sub is None:
                self._lidar_sub = self.create_subscription(
                    PointCloud2, self._lidar_topic, self._on_lidar_cloud, _SENSOR_QOS)
                self.get_logger().info(
                    f'[lidar] cek kotak vs lampu: {self._lidar_topic} '
                    f'(jarak terkecil > {self._lidar_max_dist:.1f} m -> NONE)')
        else:
            # Fase 1: subscribe satu kamera tetap
            if self._cam_sub is None:
                self._cam_sub = self.create_subscription(
                    Image,
                    self._camera_topic,
                    self._image_cb,
                    _SENSOR_QOS,
                )
                self.get_logger().info(
                    f'Camera subscription dibuat: {self._camera_topic}'
                )

        self._enabled = True

    def _stop_publishing(self):
        """Matikan timer dan hancurkan semua subscriptions."""
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None

        # Matikan timer debug lambat
        self._stop_debug_timer()

        # Hancurkan subscription image Fase 1
        if self._cam_sub is not None:
            self.destroy_subscription(self._cam_sub)
            self._cam_sub = None
            self.get_logger().info('Camera subscription (Fase 1) dihancurkan.')

        # Hancurkan subscription image Fase 2
        if self._active_image_sub is not None:
            self.destroy_subscription(self._active_image_sub)
            self._active_image_sub = None
            self._active_cam_name = ''
            self._active_image_suffix = ''
            self.get_logger().info('Active image subscription (Fase 2) dihancurkan.')
        self._image_source.reset()   # episode berikutnya coba gambar AE lagi
        self._drop_ae_probe()
        self._clear_ae_roi()
        for pub in self._ae_roi_pubs.values():
            self.destroy_publisher(pub)
        self._ae_roi_pubs.clear()
        if self._lidar_sub is not None:
            self.destroy_subscription(self._lidar_sub)
            self._lidar_sub = None
        self._lidar_msg = None
        self._lidar_pts = None
        self._lidar_pts_of = None
        self._lidar_rejected.clear()
        self._clf_state_hist.clear()
        self._clf_sent_imgs.clear()
        self._clf_final_boxes.clear()

        # camera_info subscriptions are NOT destroyed (2026-12-24): they live for the whole node
        # (created in __init__), so liveness + calibration are already known at the next enable
        # (before: cameras whose camera_info had not arrived yet were "dead" in the first tick and
        # the first camera to report won the sticky choice), and a camera_info sub -- in its own
        # callback group, i.e. another thread -- is never destroyed under a running take
        # (InvalidHandle crash 2026-12-21 / 12-24, see _SafeExecutor).
        self._dead_cams = frozenset()
        self._none_since = None
        for cam_name, sub in list(self._size_probe_subs.items()):
            self.destroy_subscription(sub)
        self._size_probe_subs.clear()
        self._cam_img_size.clear()

        # Hancurkan debug image subscriptions (debug_all_cameras path)
        if self._debug_image_subs:
            for cam_name, sub in list(self._debug_image_subs.items()):
                self.destroy_subscription(sub)
            self._debug_image_subs.clear()
            self._debug_raw.clear()
            self._debug_last_stamp.clear()
            self.get_logger().info('Debug image subscriptions (all-camera) dihancurkan.')

        # Reset state
        self._last_frame = None
        self._last_raw_image = None
        self._last_image_rx_time = None
        self._map_roi_bbox = None
        self._map_tight_bbox = None
        self._active_light = None
        self._last_gate_result = (True, 'init', None)
        self._reset_fine_hold()
        self._enabled = False

    # ------------------------------------------------------------------
    # Debug timer lifecycle (slow timer for all-camera debug)
    # ------------------------------------------------------------------

    def _start_debug_timer(self):
        """Buat timer lambat untuk debug_all_cameras publish pada debug_rate_hz."""
        if self._debug_timer is not None:
            self._debug_timer.cancel()
        debug_period = 1.0 / max(0.1, self._debug_rate_hz)
        self._debug_timer = self.create_timer(debug_period, self._debug_timer_cb)
        self.get_logger().info(
            f'[debug_all_cameras] Timer lambat dibuat: {self._debug_rate_hz} Hz '
            f'(period={debug_period:.3f}s) — decode+draw dibatasi di sini.'
        )

    def _stop_debug_timer(self):
        """Hancurkan timer lambat debug jika ada."""
        if self._debug_timer is not None:
            self._debug_timer.cancel()
            self._debug_timer = None

    # ------------------------------------------------------------------
    # Fase 2: multi-camera subscriptions
    # ------------------------------------------------------------------

    def _subscribe_all_camera_info(self):
        """Subscribe camera_info untuk semua kamera yang dikonfigurasi."""
        for cam_name in self._camera_names:
            if cam_name in self._cam_info_subs:
                continue  # sudah subscribe

            topic = f'/camera/{cam_name}/camera_info'

            # Closure: capture cam_name per iterasi
            def make_cb(name):
                def cb(msg: CameraInfo):
                    self._camera_info_cb(name, msg)
                return cb

            sub = self.create_subscription(
                CameraInfo,
                topic,
                make_cb(cam_name),
                _INFO_QOS,
                callback_group=self._info_cb_group,
            )
            self._cam_info_subs[cam_name] = sub
            self.get_logger().info(f'[Fase 2] Camera info sub: {topic}')

    def _subscribe_size_probes(self):
        """Subscribe image_raw sementara untuk kamera yang ukuran image-nya belum diketahui.

        Dipanggil setelah _subscribe_all_debug_images (kalau aktif), jadi kamera yang
        sudah punya debug sub tidak di-probe dua kali.
        """
        for cam_name in self._camera_names:
            if (cam_name in self._debug_image_subs or cam_name in self._size_probe_subs or
                    cam_name in self._cam_img_size):
                continue

            def make_probe_cb(name):
                def cb(msg: Image):
                    self._note_image_size(name, msg)
                return cb

            self._size_probe_subs[cam_name] = self.create_subscription(
                Image,
                f'/camera/{cam_name}/image_raw',
                make_probe_cb(cam_name),
                _SENSOR_QOS,
            )

    def _drop_finished_size_probes(self):
        """Hancurkan probe yang sudah dapat ukuran (di luar callback probe itu sendiri)."""
        for cam_name in [c for c in self._size_probe_subs if c in self._cam_img_size]:
            self.destroy_subscription(self._size_probe_subs.pop(cam_name))

    def _note_image_size(self, cam_name: str, msg: Image):
        size = (int(msg.width), int(msg.height))
        if self._cam_img_size.get(cam_name) != size:
            self._cam_img_size[cam_name] = size
            self._rebuild_cam_state(cam_name)

    def _subscribe_all_debug_images(self):
        """
        Subscribe image_raw SEMUA kamera untuk keperluan debug_all_cameras.

        Dipanggil hanya saat debug_all_cameras=true AND enable_debug_image=true.
        Callback HANYA menyimpan raw Image msg ke _debug_raw[cam_name] —
        TANPA decode cv_bridge. Decode dilakukan lazily oleh _debug_timer_cb.
        """
        for cam_name in self._camera_names:
            if cam_name in self._debug_image_subs:
                continue  # sudah subscribe

            topic = f'/camera/{cam_name}/image_raw'

            def make_debug_img_cb(name):
                def cb(msg: Image):
                    self._debug_image_cb(name, msg)
                return cb

            sub = self.create_subscription(
                Image,
                topic,
                make_debug_img_cb(cam_name),
                _SENSOR_QOS,
            )
            self._debug_image_subs[cam_name] = sub
            self.get_logger().info(
                f'[debug_all_cameras] Image sub (raw-only): {topic}'
            )

    def _debug_image_cb(self, cam_name: str, msg: Image):
        """
        Simpan HANYA raw Image msg dari semua kamera (debug path).

        TIDAK ada cv_bridge decode di sini — sangat ringan, hanya pointer assignment.
        Decode dilakukan di _debug_timer_cb saat timer lambat terpicu.
        """
        # Simpan msg mentah — O(1), tidak ada alokasi array besar
        self._debug_raw[cam_name] = msg
        self._note_image_size(cam_name, msg)

    def _camera_info_cb(self, cam_name: str, msg: CameraInfo):
        """Simpan intrinsic + frame_id dari camera_info."""
        self._liveness.rx(cam_name, self._now_sec())
        prev = self._cam_calib.get(cam_name)
        self._cam_calib[cam_name] = msg
        # Rebuild hanya kalau kalibrasi berubah (dulu tiap pesan: 30 Hz x 3 kamera kerja Python)
        if prev is None or cam_name not in self._cam_states or _calib_key(prev) != _calib_key(msg):
            self._rebuild_cam_state(cam_name)

    def _rebuild_cam_state(self, cam_name: str):
        """CameraState dari camera_info, K di-skala ke ukuran image_raw sebenarnya."""
        msg = self._cam_calib.get(cam_name)
        if msg is None:
            return
        # Ambil K sebagai 3x3 array (row-major dari msg.k)
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        frame_id = msg.header.frame_id
        w = msg.width
        h = msg.height

        img_size = self._cam_img_size.get(cam_name)
        if img_size is not None and w > 0 and h > 0 and img_size != (w, h):
            sx = img_size[0] / w
            sy = img_size[1] / h
            K[0, :] *= sx   # fx, skew, cx
            K[1, :] *= sy   # fy, cy
            key = (cam_name, w, h) + img_size
            if key not in self._scale_warned:
                self._scale_warned.add(key)
                aspect = '' if abs(sx - sy) < 1e-3 else \
                    ' ASPECT RATIO BEDA (image di-stretch) — cek kalibrasi/publish size.'
                self.get_logger().warn(
                    f'[Fase 2] Kamera {cam_name!r}: image {img_size[0]}x{img_size[1]} tapi '
                    f'camera_info {w}x{h} — K di-skala (sx={sx:.3f} sy={sy:.3f}).{aspect}'
                )
            w, h = img_size

        if cam_name not in self._cam_states or \
                self._cam_states[cam_name].frame_id != frame_id:
            self.get_logger().info(
                f'[Fase 2] CameraInfo {cam_name}: '
                f'frame={frame_id!r} {w}x{h} '
                f'fx={K[0,0]:.1f} fy={K[1,1]:.1f} '
                f'distorsi={msg.distortion_model or "-"} D={[round(v, 3) for v in msg.d]}'
            )

        dist = None
        if bool(self.get_parameter('use_lens_distortion').value):
            dist = lens.Distortion.from_camera_info(msg.distortion_model, list(msg.d))
        self._cam_states[cam_name] = CameraState(
            name=cam_name,
            K=K,
            frame_id=frame_id,
            width=w,
            height=h,
            dist=dist,
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: 'Odometry'):
        self._speed = (abs(float(msg.twist.twist.linear.x)), self._now_sec())

    def _is_moving(self, now_s: float) -> bool:
        """|v| > camera_switch_min_speed_mps dari odometry segar (<= 0.5 s); tanpa odometry = diam."""
        if self._speed is None:
            return False
        v, t = self._speed
        return now_s - t <= 0.5 and v > self._switch_min_speed

    # ------------------------------------------------------------------
    # Lidar check
    # ------------------------------------------------------------------

    def _on_lidar_cloud(self, msg: PointCloud2):
        self._lidar_msg = msg
        self._lidar_rx = self._now_sec()

    def _lidar_points(self):
        """(N,3) float64 of the latest fresh cloud, or None."""
        msg = self._lidar_msg
        if msg is None or self._lidar_rx is None:
            return None
        if self._now_sec() - self._lidar_rx > self._lidar_timeout:
            return None
        if self._lidar_pts_of is not msg:
            try:
                # read_points (structured), not read_points_numpy: the cloud carries fields
                # of other types (intensity uint8, ...) and read_points_numpy refuses mixed
                # datatypes even when only x/y/z are asked for.
                from sensor_msgs_py import point_cloud2
                rec = point_cloud2.read_points(
                    msg, field_names=('x', 'y', 'z'), skip_nans=True)
                self._lidar_pts = np.column_stack(
                    [np.asarray(rec['x'], dtype=np.float64),
                     np.asarray(rec['y'], dtype=np.float64),
                     np.asarray(rec['z'], dtype=np.float64)]).reshape(-1, 3)
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'[lidar] parse cloud gagal: {e}',
                                       throttle_duration_sec=10.0)
                self._lidar_pts = None
            self._lidar_pts_of = msg
        return self._lidar_pts

    def _lookup_T(self, target: str, source: str):
        from rclpy.time import Time as RclpyTime
        from autoware_pedestrian_light_detector.roi_projector import _quat_to_matrix
        t = self._tf_buffer.lookup_transform(target, source, RclpyTime())
        tr, ro = t.transform.translation, t.transform.rotation
        return lidar_check.transform_matrix(
            _quat_to_matrix(ro.x, ro.y, ro.z, ro.w), [tr.x, tr.y, tr.z])

    def _lidar_verdict(self, box, cam_frame: str):
        """lidar_check.Verdict untuk kotak (x,y,w,h) kamera aktif, atau None (tidak dicek)."""
        if not self._lidar_enable or self._tf_buffer is None:
            return None
        light = self._active_light
        cam_state = self._cam_states.get(self._active_cam_name)
        if light is None or cam_state is None or cam_state.frame_id != cam_frame:
            return None
        pts = self._lidar_points()
        if pts is None:
            self.get_logger().warn(
                f'[lidar] {self._lidar_topic} basi/tidak ada — kotak tidak dicek',
                throttle_duration_sec=10.0)
            return None
        res = project_point(light.midpoint, cam_state.K, cam_state.frame_id,
                            self._tf_buffer, stamp=None)
        if res is None:
            return None
        try:
            cloud_frame = self._lidar_msg.header.frame_id
            T_cam = self._lookup_T(cam_state.frame_id, cloud_frame)
            T_map = self._lookup_T('map', cloud_frame)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'[lidar] tf gagal: {e}', throttle_duration_sec=10.0)
            return None
        return lidar_check.check(
            pts, T_cam, T_map, cam_state.K, box, np.asarray(light.points, dtype=float), res[2],
            max_dist_m=self._lidar_max_dist, behind_margin_m=self._lidar_behind,
            min_points=self._lidar_min_points, dist=cam_state.dist)

    def _drop_ae_probe(self):
        if self._ae_probe_sub is not None:
            self.destroy_subscription(self._ae_probe_sub)
            self._ae_probe_sub = None
            self._ae_probe_cam = ''

    def _update_ae_probe(self, cam_name: str):
        """Kamera aktif sedang fallback ke image_raw: dengar topik AE-nya; begitu AE kirim
        frame lagi, kembali ke AE. Bukan fallback: probe tidak perlu."""
        src = self._image_source
        if src.should_return(cam_name):
            self.get_logger().info(
                f'[AE] {ae_feed.image_topic(cam_name, src.preferred)} hidup lagi — kembali '
                'ke gambar AE')
            self._drop_ae_probe()
            self._ensure_image_sub(cam_name)
            return
        if not src.on_fallback(cam_name):
            self._drop_ae_probe()
            return
        if self._ae_probe_sub is not None and self._ae_probe_cam == cam_name:
            return
        self._drop_ae_probe()

        def probe_cb(_msg: Image, name=cam_name):
            src.preferred_frame(self._now_sec(), name)

        self._ae_probe_sub = self.create_subscription(
            Image, ae_feed.image_topic(cam_name, src.preferred), probe_cb, _SENSOR_QOS)
        self._ae_probe_cam = cam_name

    # ------------------------------------------------------------------
    # ROI AE ke leopard_cam_driver
    # ------------------------------------------------------------------

    def _create_ae_roi_pubs(self):
        if not self._ae_roi_enable:
            return
        for cam_name in self._camera_names:
            if cam_name in self._ae_roi_pubs:
                continue
            topic = ae_feed.image_topic(cam_name, self._ae_roi_topic_suffix)
            # driver: QoS(1).best_effort()
            self._ae_roi_pubs[cam_name] = self.create_publisher(
                RegionOfInterest, topic, _SENSOR_QOS)
        if self._ae_roi_pubs:
            self.get_logger().info(
                f'[AE] ROI ke driver: /camera/<cam>/{self._ae_roi_topic_suffix} '
                f'untuk {sorted(self._ae_roi_pubs)}')

    def _publish_ae_roi(self, cam_name: str, roi):
        pub = self._ae_roi_pubs.get(cam_name)
        if pub is None:
            return
        msg = RegionOfInterest()
        if roi is not None:
            msg.x_offset, msg.y_offset, msg.width, msg.height = (int(v) for v in roi)
        msg.do_rectify = False   # piksel image yang dipublish (sama dgn crop classifier)
        pub.publish(msg)

    def _send_ae_roi(self, cam_name: str, padded_bbox):
        """Kotak padded kamera aktif ke driver; kamera lama yang tadinya diberi ROI -> 0."""
        if not self._ae_roi_enable:
            return
        if self._ae_roi_cam and self._ae_roi_cam != cam_name:
            self._publish_ae_roi(self._ae_roi_cam, None)
            self._ae_roi_cam = ''
        cam_state = self._cam_states.get(cam_name)
        roi = None
        if cam_state is not None:
            roi = ae_feed.bbox_to_roi(padded_bbox, cam_state.width, cam_state.height)
        self._publish_ae_roi(cam_name, roi)
        self._ae_roi_cam = cam_name if roi is not None else ''

    def _clear_ae_roi(self):
        """Tidak ada target: driver langsung kembali ke default ROI."""
        if self._ae_roi_cam:
            self._publish_ae_roi(self._ae_roi_cam, None)
            self._ae_roi_cam = ''

    def _ensure_image_sub(self, cam_name: str):
        """
        Pastikan hanya satu image_raw yang di-subscribe: kamera terpilih.

        Jika kamera berubah: destroy lama, buat baru.
        """
        suffix = self._image_source.suffix_for(cam_name)
        if (cam_name == self._active_cam_name and self._active_image_sub is not None and
                suffix == self._active_image_suffix):
            return  # sudah benar

        # Hancurkan subscription lama jika berbeda kamera
        if self._active_image_sub is not None:
            self.destroy_subscription(self._active_image_sub)
            self._active_image_sub = None
            self.get_logger().info(
                f'[Fase 2] Image sub lama ({self._active_cam_name!r}) dihancurkan.'
            )

        # Buat subscription baru
        topic = ae_feed.image_topic(cam_name, suffix)
        self._active_image_sub = self.create_subscription(
            Image,
            topic,
            self._image_cb,
            _SENSOR_QOS,
        )
        self._active_cam_name = cam_name
        self._active_image_suffix = suffix
        self._image_source.subscribed(self._now_sec(), cam_name)
        self._last_frame = None        # reset frame saat ganti kamera
        self._last_raw_image = None    # reset raw image (autoware backend) saat ganti kamera
        self._clf_last_stamp = None
        self._last_image_rx_time = None
        self._reset_fine_hold()        # bbox kamera lama tidak berlaku di kamera baru
        self._none_since = None        # kamera baru dapat waktu penuh sebelum boleh pindah lagi
        self.get_logger().info(
            f'[Fase 2] Image sub baru: {topic}'
        )

    # ------------------------------------------------------------------
    # Camera image callback (klasifikasi — tetap decode setiap frame)
    # ------------------------------------------------------------------

    def _image_cb(self, msg: Image):
        """Simpan frame BGR terakhir; konversi via cv_bridge (untuk klasifikasi)."""
        if self._bridge is None:
            return
        # Selalu simpan raw Image msg untuk backend autoware
        # (direpublish ke ~/clf/image dengan stamp asli)
        self._last_raw_image = msg
        self._last_image_rx_time = self.get_clock().now()
        self._image_source.image(self._now_sec())
        if self._active_cam_name:
            self._note_image_size(self._active_cam_name, msg)
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self._last_frame = bgr
        except Exception as e:
            self.get_logger().warn(
                f'cv_bridge konversi gagal: {e}',
                throttle_duration_sec=5.0,
            )

    # ------------------------------------------------------------------
    # Gated classify — HSV + geometric gate (anti false-positive)
    # ------------------------------------------------------------------

    def _gated_classify(
        self,
        roi: 'np.ndarray',
        padded_bbox: tuple,
        tight_bbox,
    ) -> tuple:
        """
        Klasifikasikan ROI melalui HSV classifier lalu validasi secara geometris.

        Langkah:
        1. Panggil classifier.classify_detailed(roi) untuk mendapatkan state,
           confidence, dan winning_mask (mask warna pemenang dalam koordinat ROI).
        2. Konversi tight_bbox dari koordinat IMAGE ke koordinat ROI lokal
           (dengan mengurangi origin padded_bbox).
        3. Panggil geometric_gate(winning_mask, tight_box_in_roi, geom_params).
        4. Jika gate menolak → kembalikan (STATE_NONE, 0.0) — bukan warna yang
           terdeteksi di lokasi lampu. Catat alasan di log throttled.
        5. Jika gate menerima → kembalikan state dan confidence asli.

        Gate berlaku untuk SEMUA state (RED dan GREEN) sehingga objek merah
        besar di luar lampu juga tidak memicu STATE_RED.

        Parameters
        ----------
        roi          : np.ndarray BGR — crop padded_bbox dari frame.
        padded_bbox  : (x1,y1,x2,y2) koordinat IMAGE — origin untuk konversi.
        tight_bbox   : (x1,y1,x2,y2) koordinat IMAGE — kotak ketat lampu.
                       Boleh None jika proyeksi gagal (gate otomatis dilewati).

        Returns
        -------
        (raw_state, raw_conf) setelah gate diterapkan.
        """
        try:
            raw_state, raw_conf, winning_mask, _, _ = \
                self._classifier.classify_detailed(roi)
        except Exception as e:
            self.get_logger().warn(
                f'Classifier error (map): {e}',
                throttle_duration_sec=5.0,
            )
            self._last_gate_result = (True, 'classifier-error', None)
            return STATE_NONE, 0.0

        # Jika classifier sudah STATE_NONE, tidak perlu gate
        if raw_state == STATE_NONE:
            self._last_gate_result = (True, 'state-none', None)
            return raw_state, raw_conf

        # Konversi tight_bbox (koordinat IMAGE) → tight_box_in_roi (koordinat ROI)
        tight_box_in_roi = None
        if tight_bbox is not None:
            px1, py1, _, _ = padded_bbox
            tx1, ty1, tx2, ty2 = tight_bbox
            # Geser ke koordinat ROI lokal
            tx1_r = tx1 - px1
            ty1_r = ty1 - py1
            tx2_r = tx2 - px1
            ty2_r = ty2 - py1
            # Clamp ke dimensi ROI (tidak boleh negatif atau melampaui ROI)
            roi_h, roi_w = roi.shape[:2]
            tx1_r = max(0, min(tx1_r, roi_w - 1))
            ty1_r = max(0, min(ty1_r, roi_h - 1))
            tx2_r = max(tx1_r + 1, min(tx2_r, roi_w))
            ty2_r = max(ty1_r + 1, min(ty2_r, roi_h))
            tight_box_in_roi = (tx1_r, ty1_r, tx2_r, ty2_r)

        # Jalankan geometric gate
        accepted, reason, centroid_in_roi = geometric_gate(
            winning_mask, tight_box_in_roi, self._geom_params
        )
        self._last_gate_result = (accepted, reason, centroid_in_roi)

        if not accepted:
            state_name = _STATE_NAMES.get(raw_state, str(raw_state))
            self.get_logger().warn(
                f'[Geom Gate] Deteksi {state_name} DITOLAK — {reason}. '
                f'Publish STATE_NONE.',
                throttle_duration_sec=2.0,
            )
            return STATE_NONE, 0.0

        return raw_state, raw_conf

    # ------------------------------------------------------------------
    # Autoware backend: signals callback
    # ------------------------------------------------------------------

    def _on_clf_signals(self, msg: 'TrafficLightArray'):
        """
        Callback dari ~/clf/traffic_signals (TrafficLightArray dari external CNN).

        Mengambil elemen pertama dari signal pertama, memetakan color → state,
        lalu menyimpan hasilnya ke cache AutowareClassifier.

        Color mapping (tier4_perception_msgs/TrafficLightElement):
          RED(1)   -> STATE_RED
          GREEN(3) -> STATE_GREEN
          lainnya  -> STATE_NONE
        """
        if self._classifier is None:
            return
        if not msg.signals:
            return

        first_signal = msg.signals[0]
        if not first_signal.elements:
            return

        element = first_signal.elements[0]

        # Frame yang kotaknya ditolak lidar check (benda dekat robot, bukan lampu) -> NONE.
        rejected = self._lidar_rejected.pop(
            (msg.header.stamp.sec, msg.header.stamp.nanosec), None)

        # TrafficLightElement.color: RED=1, GREEN=3 (dari .msg file)
        color = element.color
        if color == 1:    # RED
            state = STATE_RED
        elif color == 3:  # GREEN
            state = STATE_GREEN
        else:
            state = STATE_NONE
        conf = float(element.confidence)
        overridden = False
        if self._color_check_enable:
            verdict, feat = self._color_verdict((msg.header.stamp.sec, msg.header.stamp.nanosec))
            clf_name = {STATE_RED: 'red', STATE_GREEN: 'green'}.get(state, 'none')
            result = color_check.override_safe(
                clf_name, conf, verdict, self._color_keep_conf, self._color_red_to_green)
            self._color_count[f'{clf_name}->{result}'] += 1
            if result != clf_name:
                overridden = True
                state = {'red': STATE_RED, 'green': STATE_GREEN}.get(result, STATE_NONE)
                conf = max(conf, self._autoware_min_confidence) if state != STATE_NONE else 0.0
                self.get_logger().info(
                    f'[color] classifier {clf_name.upper()} ({float(element.confidence):.2f}) '
                    f'-> {result.upper()} (jendela atas: merah max={feat.redness_max:.0f} '
                    f'p90={feat.redness_p90:.0f} sat={feat.sat_mean:.0f})',
                    throttle_duration_sec=1.0)
            if sum(self._color_count.values()) >= 100:
                self.get_logger().info('[color] 100 hasil terakhir: ' + ' '.join(
                    f'{k}={v}' for k, v in sorted(self._color_count.items())))
                self._color_count.clear()
        if not overridden and conf < self._autoware_min_confidence:
            state = STATE_NONE
        if state == STATE_GREEN and conf < self._green_min_conf:
            state = STATE_NONE   # unsure green -> never a GO
        if rejected is not None:
            state = STATE_NONE
        self._clf_state_hist.append(state)
        state = roi_refine.majority(self._clf_state_hist, self._majority_window, STATE_NONE)

        now_sec = self.get_clock().now().nanoseconds * 1e-9

        # update_result hanya ada di AutowareClassifier; guard type untuk keamanan
        if hasattr(self._classifier, 'update_result'):
            self._classifier.update_result(state, conf, now_sec)

    # ------------------------------------------------------------------
    # Publish callback (timer utama — publish_rate_hz)
    # ------------------------------------------------------------------

    def _on_target_light(self, msg: 'PedestrianLightTarget'):
        ids = [int(i) for i in msg.light_ids]
        if ids != self._target_light_ids:
            self.get_logger().info(
                f'Target light: crossing={msg.crossing_id} lights={ids or "none"}')
            # State yang sudah di-commit milik lampu sebelumnya — jangan dibawa ke target baru.
            self._raw_state_buf.clear()
            self._committed_state = STATE_NONE
            self._committed_conf = 0.0
            self._reset_fine_hold()
        self._target_light_ids = ids

    def _image_is_fresh(self) -> bool:
        """
        True jika gambar terakhir diterima <= max_image_age_sec yang lalu.

        Tanpa ini, kamera yang macet membuat gambar terakhir diklasifikasi ulang terus dan
        warna terakhir (mis. GREEN) dilaporkan selamanya.  Saat basi: buang juga state
        yang sudah di-commit, supaya tidak terbawa ketika gambar datang lagi.
        """
        rx = self._last_image_rx_time
        fresh = rx is not None and (
            (self.get_clock().now() - rx).nanoseconds * 1e-9 <= self._max_image_age_sec)
        if not fresh:
            self.get_logger().warn(
                f'Gambar kamera {self._active_cam_name or self._camera_topic!r} basi '
                f'(> {self._max_image_age_sec:.2f} s) — publish NONE.',
                throttle_duration_sec=3.0,
            )
            self._raw_state_buf.clear()
            self._committed_state = STATE_NONE
            self._committed_conf = 0.0
        return fresh

    def _candidate_lights(self) -> list:
        """Lampu yang boleh dipilih: target dari FSM, atau semua lampu sebelum ada target."""
        if self._target_light_ids is None:
            return self._lights
        return [lt for lt in self._lights if int(lt.way_id) in self._target_light_ids]

    def _reported_light_id(self) -> int:
        """light_id untuk PedestrianLightState: lampu yang sedang diklasifikasi.

        Mode map memilih lampu sendiri.  Mode lain (force / full / static) tidak tahu lampu
        mana yang dilihat kamera; diasumsikan lampu target, karena aimer mengarah ke sana.
        """
        if self._active_light is not None:
            return int(self._active_light.way_id)
        if self._target_light_ids:
            return self._target_light_ids[0]
        return 0

    def _publish_cb(self):
        # Mode 'force': perilaku mock lama.
        if self._backend == 'force':
            self._publish_forced()
            return

        # Mode map (Fase 2)
        if self._roi_source == 'map':
            self._publish_cb_map()
            return

        # Mode full / static (Fase 1)
        if self._last_frame is None or not self._image_is_fresh():
            self._publish_state(STATE_NONE, 0.0)
            return

        roi = self._get_roi(self._last_frame)

        try:
            raw_state, raw_conf = self._classifier.classify(roi)
        except Exception as e:
            self.get_logger().warn(
                f'Classifier error: {e}',
                throttle_duration_sec=5.0,
            )
            raw_state, raw_conf = STATE_NONE, 0.0

        self._update_committed(raw_state, raw_conf)
        self._publish_state(self._committed_state, self._committed_conf)

        if self._enable_debug_image:
            self._publish_debug_image(
                self._last_frame, roi, self._committed_state,
                self._committed_conf,
            )

    def _publish_cb_map(self):
        """
        Fase 2: update proyeksi, pilih kamera, classify ROI, publish state.

        Alur:
        1. Jalankan projector_select -> (cam_name, bbox, light) atau None.
        2. Jika ada: ensure_image_sub, simpan bbox.
        3. Jika ada frame + bbox: crop -> classify -> smoothing -> publish.
        4. Jika tidak ada yang terlihat: publish STATE_NONE.

        CATATAN: _publish_debug_all_cameras TIDAK dipanggil di sini.
        Ia dipanggil oleh _debug_timer_cb (timer lambat debug_rate_hz).
        """
        # Jalankan seleksi kamera (requires tf + camera_info sudah ada)
        if not self._cam_states:
            # Belum ada camera_info sama sekali
            self.get_logger().warn(
                '[Fase 2] Belum ada camera_info — tunggu subscriber.',
                throttle_duration_sec=5.0,
            )
            self._publish_state(STATE_NONE, 0.0)
            return

        candidates = self._candidate_lights()
        if not candidates:
            # Tidak ada lampu di peta, atau crossing aktif tidak punya lampu
            self._active_light = None
            self._clear_ae_roi()
            self._publish_state(STATE_NONE, 0.0)
            return

        self._drop_finished_size_probes()
        now_s = self._now_sec()
        cams_all = list(self._cam_states.values())
        alive = self._liveness.alive(cams_all, now_s)
        alive_names = {c.name for c in alive}
        dead = frozenset(c.name for c in cams_all) - alive_names
        if dead != self._dead_cams:
            revived = sorted(self._dead_cams - dead)
            if revived:
                self.get_logger().info(
                    f'[Fase 2] Kamera {revived} mengirim data lagi (>= '
                    f'{self._liveness.revive_sec:.1f} s) — boleh dipakai kalau perlu ganti kamera')
            if dead:
                self.get_logger().warn(
                    f'[Fase 2] Kamera tanpa data > {self._camera_alive_timeout_sec:.1f} s: '
                    f'{sorted(dead)} — tidak dipilih; pakai {sorted(alive_names)}')
            self._dead_cams = dead
        if not alive:
            self.get_logger().warn(
                '[Fase 2] Tidak ada kamera yang mengirim data — publish NONE.',
                throttle_duration_sec=3.0,
            )
            self._map_roi_bbox = None
            self._map_tight_bbox = None
            self._active_light = None
            self._clear_ae_roi()
            self._publish_state(STATE_NONE, 0.0)
            return
        none_for = now_s - self._none_since if self._none_since is not None else 0.0
        moving = self._is_moving(now_s)
        result, why = select_sticky(
            candidates,
            alive,
            self._tf_buffer,
            current_cam=self._active_cam_name,
            switch_away=moving and none_for >= self._switch_none_sec,
            margin_px=self._roi_margin_px,
            light_radius_m=self._light_radius_m,
            tight_box_height_scale=self._tight_box_height_scale,
        )
        if result is not None and self._active_cam_name and result[0] != self._active_cam_name:
            self.get_logger().warn(
                f'[Fase 2] Ganti kamera {self._active_cam_name} -> {result[0]}: {why} '
                f'(NONE {none_for:.1f} s, bergerak={moving})')

        if result is None:
            # Tidak ada lampu dalam FOV kamera mana pun
            self.get_logger().warn(
                '[Fase 2] Tidak ada lampu dalam FOV — publish NONE.',
                throttle_duration_sec=3.0,
            )
            self._map_roi_bbox = None
            self._map_tight_bbox = None
            self._active_light = None
            self._clear_ae_roi()
            self._publish_state(STATE_NONE, 0.0)
            return

        sel_cam_name, sel_padded_bbox, sel_tight_bbox, sel_light = result

        # Pastikan image kamera terpilih di-subscribe (gambar AE, atau image_raw kalau fallback)
        self._ensure_image_sub(sel_cam_name)
        if self._image_source.check(self._now_sec()):
            self.get_logger().warn(
                f'[AE] {ae_feed.image_topic(sel_cam_name, self._active_image_suffix)} diam '
                f'>= {self._image_source.fallback_sec:.1f} s — pindah ke '
                f'{ae_feed.image_topic(sel_cam_name, self._image_source.fallback)} '
                'sampai detector di-disable')
            self._ensure_image_sub(sel_cam_name)
        self._update_ae_probe(sel_cam_name)
        # Kotak padded (berwarna di debug image) -> ROI AE driver kamera ini
        self._send_ae_roi(sel_cam_name, sel_padded_bbox)

        # Simpan bbox + light untuk debug image
        self._map_roi_bbox = sel_padded_bbox
        self._map_tight_bbox = sel_tight_bbox
        self._active_light = sel_light

        # Butuh frame dari kamera terpilih
        if self._last_frame is None:
            self.get_logger().warn(
                f'[Fase 2] Menunggu frame dari {sel_cam_name!r}...',
                throttle_duration_sec=5.0,
            )
            self._publish_state(STATE_NONE, 0.0)
            return
        if not self._image_is_fresh():
            self._publish_state(STATE_NONE, 0.0)
            return

        # Crop ROI padded dari bbox (sama seperti sebelumnya)
        x1, y1, x2, y2 = sel_padded_bbox
        roi = self._last_frame[y1:y2, x1:x2]

        if roi.size == 0:
            self._publish_state(STATE_NONE, 0.0)
            return

        # ---- Autoware backend path ----
        if self._backend == 'autoware':
            self._publish_cb_map_autoware(sel_padded_bbox, sel_tight_bbox, sel_cam_name)
            return

        # ---- HSV backend path (tidak berubah) ----
        # Classify + Geometric gate
        raw_state, raw_conf = self._gated_classify(
            roi, sel_padded_bbox, sel_tight_bbox
        )
        roi_box = sel_tight_bbox if sel_tight_bbox is not None else sel_padded_bbox
        self._publish_roi_offset(
            (roi_box[0] + roi_box[2]) / 2.0, self._last_frame.shape[1])

        self._update_committed(raw_state, raw_conf)
        self._publish_state(self._committed_state, self._committed_conf)

        # Debug kamera aktif (single-cam, publish_rate_hz — decode sudah ada
        # dari _image_cb untuk klasifikasi, jadi ini tidak menambah decode baru)
        if self._enable_debug_image:
            self._publish_debug_image_map(
                self._last_frame,
                sel_padded_bbox,
                sel_tight_bbox,
                sel_cam_name,
                self._committed_state,
                self._committed_conf,
            )
        # TIDAK ada pemanggilan _publish_debug_all_cameras di sini.
        # Ia dijalankan oleh _debug_timer_cb agar rate-limited.

    # ------------------------------------------------------------------
    # Autoware backend: sub-routine publish_cb_map
    # ------------------------------------------------------------------

    def _make_rois_msg(self, bbox, stamp, frame_id: str) -> 'TrafficLightRoiArray':
        """TrafficLightRoiArray satu ROI pedestrian (autoware_light_id) dari bbox (x1,y1,x2,y2)."""
        from sensor_msgs.msg import RegionOfInterest
        x1, y1, x2, y2 = bbox
        roi_msg = RegionOfInterest()
        roi_msg.x_offset = max(0, int(x1))
        roi_msg.y_offset = max(0, int(y1))
        roi_msg.width = max(0, int(x2) - max(0, int(x1)))
        roi_msg.height = max(0, int(y2) - max(0, int(y1)))
        roi_msg.do_rectify = False

        tl_roi = TrafficLightRoi()
        tl_roi.roi = roi_msg
        tl_roi.traffic_light_id = self._autoware_light_id
        tl_roi.traffic_light_type = 1  # PEDESTRIAN_TRAFFIC_LIGHT

        rois_msg = TrafficLightRoiArray()
        rois_msg.header.stamp = stamp  # EXACT same stamp as republished image
        rois_msg.header.frame_id = frame_id
        rois_msg.rois = [tl_roi]
        return rois_msg

    def _reset_fine_hold(self):
        self._fine_last_box = None
        self._fine_last_time = None
        self._fine_last_rough = None
        self._ff_hold.reset()
        self._ff_pending.clear()

    def _on_ff_objects(self, msg: 'DetectedObjectsWithFeature'):
        """Deteksi YOLOX full-frame -> bbox lampu target -> classifier (clf/final_rois).

        Pilihan bbox di roi_refine.refine(): deteksi tegak seukuran housing di dalam ROI kasar
        peta yang paling dekat ke titik proyeksi; miss -> bbox terakhir (hold); masih kosong ->
        kotak peta di titik proyeksi.  Stamp = stamp gambar, jadi classifier tetap exact-sync.
        """
        if self._final_rois_pub is None:
            return
        pending = self._ff_pending.pop((msg.header.stamp.sec, msg.header.stamp.nanosec), None)
        if pending is None:
            return   # frame lama / kamera atau target sudah ganti
        rough, center, expect_wh, img_wh, frame_id = pending
        dets = []
        for obj in msg.feature_objects:
            if self._ff_ped_only:
                cls = obj.object.classification
                # autoware_perception_msgs ObjectClassification.PEDESTRIAN = 7
                if not cls or max(cls, key=lambda c: c.probability).label != 7:
                    continue
            r = obj.feature.roi
            dets.append((int(r.x_offset), int(r.y_offset), int(r.width), int(r.height),
                         float(obj.object.existence_probability)))
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        box, source = roi_refine.refine(
            dets, rough, center, expect_wh, img_wh, self._ff_hold, now_sec,
            self._ff_min_aspect, self._ff_min_h_ratio, self._ff_max_h_ratio,
            self._fallback_scale_w, self._fallback_scale_h,
            require_full_inside=self._ff_require_full_inside)
        self._ff_source_count[source] += 1
        x, y, w, h = box
        verdict = self._lidar_verdict(box, frame_id)
        if verdict is not None and not verdict.ok:
            key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            self._lidar_rejected[key] = verdict
            while len(self._lidar_rejected) > 50:
                self._lidar_rejected.popitem(last=False)
            self._lidar_reject_count += 1
            self.get_logger().warn(
                f'[lidar] kotak {source} ditolak: {verdict.n_front} titik di depan kamera, '
                f'terdekat {verdict.min_dist_m:.1f} m dari lampu '
                f'(> {self._lidar_max_dist:.1f} m) -> NONE',
                throttle_duration_sec=1.0)
        px, py, pw, ph = roi_refine.grow_box(
            roi_refine.pad_box(box, self._clf_box_pad, img_wh[0], img_wh[1]),
            self._clf_box_grow, img_wh[0], img_wh[1])
        self._final_rois_pub.publish(
            self._make_rois_msg((px, py, px + pw, py + ph), msg.header.stamp, frame_id))
        if self._color_check_enable:
            self._remember(self._clf_final_boxes,
                           (msg.header.stamp.sec, msg.header.stamp.nanosec), (x, y, w, h))
        self._publish_roi_offset(x + w / 2.0, img_wh[0])
        total = sum(self._ff_source_count.values())
        if total >= 100:
            self.get_logger().info(
                '[fullframe] sumber ROI 100 frame terakhir: '
                + ' '.join(f'{k}={v}' for k, v in sorted(self._ff_source_count.items()))
                + (f' lidar_reject={self._lidar_reject_count}' if self._lidar_reject_count else ''))
            self._ff_source_count.clear()
            self._lidar_reject_count = 0

    def _on_fine_rois(self, msg: 'TrafficLightRoiArray'):
        """Output fine detector -> classifier, isi frame yang miss dengan bbox terakhir.

        Stamp msg = stamp image yang sama (fine detector menyalin header ROI kasar), jadi
        classifier tetap bisa exact-sync dengan ~/clf/image.
        """
        if self._final_rois_pub is None:
            return
        now = self.get_clock().now()
        out = TrafficLightRoiArray()
        out.header = msg.header
        for tl_roi in msg.rois:
            r = tl_roi.roi
            if tl_roi.traffic_light_id == self._autoware_light_id:
                if r.width > 0 and r.height > 0:
                    self._fine_last_box = (r.x_offset, r.y_offset, r.width, r.height)
                    self._fine_last_time = now
                elif self._fine_hold_valid(now):
                    x, y, w, h = self._fine_last_box
                    tl_roi.roi.x_offset, tl_roi.roi.y_offset = x, y
                    tl_roi.roi.width, tl_roi.roi.height = w, h
                if tl_roi.roi.width > 0 and tl_roi.roi.height > 0:
                    box = (tl_roi.roi.x_offset, tl_roi.roi.y_offset,
                           tl_roi.roi.width, tl_roi.roi.height)
                    if self._clf_img_wh is not None:
                        box = roi_refine.grow_box(
                            roi_refine.pad_box(box, self._clf_box_pad, *self._clf_img_wh),
                            self._clf_box_grow, *self._clf_img_wh)
                        (tl_roi.roi.x_offset, tl_roi.roi.y_offset, tl_roi.roi.width,
                         tl_roi.roi.height) = box
                    if self._color_check_enable:
                        # the crop the classifier gets (padded / grown)
                        self._remember(self._clf_final_boxes,
                                       (msg.header.stamp.sec, msg.header.stamp.nanosec), box)
            out.rois.append(tl_roi)
        self._final_rois_pub.publish(out)

    @staticmethod
    def _remember(store: 'collections.OrderedDict', key, value, limit: int = 30):
        store[key] = value
        while len(store) > limit:
            store.popitem(last=False)

    def _color_verdict(self, stamp_key) -> tuple:
        """(verdict 'red'|'green'|None, Features|None) for the frame the classifier just did."""
        img = self._clf_sent_imgs.pop(stamp_key, None)
        box = self._clf_final_boxes.pop(stamp_key, None)
        if img is None or box is None or not color_check.full_lamp_box(
                int(box[2]), int(box[3]), self._color_params):
            return None, None
        crop = color_check.crop_image_msg(img.data, img.width, img.height, img.step,
                                          img.encoding, box)
        feat = color_check.top_window_features(crop)
        return color_check.judge(feat, self._color_params), feat

    def _fine_hold_valid(self, now) -> bool:
        """bbox terakhir masih boleh dipakai: belum basi dan masih di dalam ROI kasar sekarang."""
        if (self._fine_last_box is None or self._fine_last_time is None or
                self._autoware_fine_hold_sec <= 0.0):
            return False
        if (now - self._fine_last_time).nanoseconds * 1e-9 > self._autoware_fine_hold_sec:
            return False
        rough = self._fine_last_rough
        if rough is None:
            return False
        x, y, w, h = self._fine_last_box
        return rough[0] <= x and rough[1] <= y and x + w <= rough[2] and y + h <= rough[3]

    def _expect_size_px(self, cam_state, fallback_w: float, fallback_h: float) -> tuple:
        """Ukuran housing lampu aktif dalam piksel (dari jarak kamera), fallback = tight bbox."""
        light = self._active_light
        if cam_state is not None and light is not None:
            res = project_point(light.midpoint, cam_state.K, cam_state.frame_id,
                                self._tf_buffer, stamp=None)
            if res is not None and res[2] > 0.1:
                depth = res[2]
                return (max(4.0, cam_state.K[0, 0] * self._autoware_expect_width_m / depth),
                        max(8.0, cam_state.K[1, 1] * self._autoware_expect_height_m / depth))
        return float(fallback_w), float(fallback_h)

    def _publish_cb_map_autoware(
        self,
        sel_padded_bbox: tuple,
        sel_tight_bbox,
        sel_cam_name: str,
    ):
        """
        Autoware backend branch untuk _publish_cb_map.

        Langkah:
        1. Buat TrafficLightRoiArray dari sel_padded_bbox + autoware_light_id.
        2. Republish self._last_raw_image ke ~/clf/image dengan stamp asli.
        3. Publish ROI array ke ~/clf/rois dengan stamp yang SAMA.
        4. Ambil state dari classify_cached(now_sec) — tidak ada gating geometris.
        5. Update anti-flicker + publish state + debug image.

        Syarat exact-time-sync antara image dan rois:
          Keduanya menggunakan stamp dari self._last_raw_image.header.stamp.
          Autoware classifier memakai exact (tidak approximate) sync, sehingga
          timestamp HARUS identik byte-for-byte.
        """
        if self._clf_image_pub is None or self._clf_rois_pub is None:
            # Tier4 msgs tidak tersedia; publish STATE_NONE
            self._publish_state(STATE_NONE, 0.0)
            return

        raw_img = self._last_raw_image
        if raw_img is None:
            self._publish_state(STATE_NONE, 0.0)
            return

        # Stamp dari raw image (akan dipakai untuk KEDUA pesan: image + rois)
        img_stamp = raw_img.header.stamp

        # Rate ke YOLOX/classifier dibatasi autoware_clf_rate_hz (hemat CPU); gambar yang sama
        # tidak dikirim dua kali. Di tick yang dilewati state tetap dari hasil classifier terakhir.
        now_s = self._now_sec()
        stamp_key = (img_stamp.sec, img_stamp.nanosec)
        send = stamp_key != self._clf_last_stamp and (
            self._clf_rate_hz <= 0.0 or self._clf_last_send is None or
            now_s - self._clf_last_send >= 1.0 / self._clf_rate_hz - 1e-3)
        if send:
            self._clf_last_send = now_s
            self._clf_last_stamp = stamp_key
            self._send_to_classifier(raw_img, img_stamp, sel_padded_bbox, sel_tight_bbox,
                                     sel_cam_name)
        self._finish_cb_map_autoware(sel_padded_bbox, sel_tight_bbox, sel_cam_name)

    def _send_to_classifier(self, raw_img, img_stamp, sel_padded_bbox, sel_tight_bbox,
                            sel_cam_name: str):
        """Gambar + ROI (kasar / fine / langsung) ke YOLOX & classifier, stamp sama."""
        # --- Republish raw image (unchanged) ---
        self._clf_image_pub.publish(raw_img)
        self._clf_img_wh = (int(raw_img.width), int(raw_img.height))
        if self._color_check_enable:
            self._remember(self._clf_sent_imgs, (img_stamp.sec, img_stamp.nanosec), raw_img)

        # --- Bangun TrafficLightRoiArray ---
        # Pakai TIGHT bbox (proyeksi 3D lampu — sama dgn yang dipakai geometric gate HSV),
        # BUKAN padded. Ini = filter 3D posisi versi CNN: classifier cuma lihat region
        # lampu, clutter (bus/tiang) di luar tight box ke-exclude. Juga cara CNN dipakai
        # (crop ketat seperti output fine_detector). Fallback ke padded kalau tight None/invalid.
        bbox_for_clf = sel_tight_bbox if sel_tight_bbox is not None else sel_padded_bbox
        x1, y1, x2, y2 = bbox_for_clf
        if int(x2) - int(x1) < 2 or int(y2) - int(y1) < 2:
            # tight degenerate → pakai padded biar classifier tetap dpt crop valid
            x1, y1, x2, y2 = sel_padded_bbox

        cam_state = self._cam_states.get(sel_cam_name)
        frame_id = cam_state.frame_id if cam_state is not None else f'camera_{sel_cam_name}'

        if self._roi_refiner == 'fullframe':
            # YOLOX full-frame mendeteksi di clf/image; hasilnya dipadankan di _on_ff_objects
            # dengan ROI kasar + titik proyeksi frame yang sama (key = stamp gambar).
            cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            m = self._autoware_rough_margin_px
            img_w = int(raw_img.width)
            img_h = int(raw_img.height)
            rough = (max(0, int(x1) - m), max(0, int(y1) - m),
                     min(img_w, int(x2) + m), min(img_h, int(y2) + m))
            ew, eh = self._expect_size_px(cam_state, x2 - x1, y2 - y1)
            self._ff_pending[(img_stamp.sec, img_stamp.nanosec)] = (
                rough, (cx, cy), (ew, eh), (img_w, img_h), frame_id)
            while len(self._ff_pending) > 30:
                self._ff_pending.popitem(last=False)
            # clf/rois = ROI kasar, hanya untuk debug/visualisasi (classifier baca final_rois)
            self._clf_rois_pub.publish(self._make_rois_msg(rough, img_stamp, frame_id))
        elif self._autoware_fine_detector:
            # Fine detector: tight bbox = pusat lampu menurut peta; kirim area cari longgar
            # di sekitarnya (ROI kasar) + expect ROI seukuran housing di pusat yang sama.
            cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            m = self._autoware_rough_margin_px
            img_w = int(raw_img.width)
            img_h = int(raw_img.height)
            if self._rough_size[0] > 0 and self._rough_size[1] > 0:
                k = img_w / 640.0
                rough = roi_refine.centered_roi(cx, cy, round(self._rough_size[0] * k),
                                                round(self._rough_size[1] * k), img_w, img_h)
            else:
                rough = (max(0, int(x1) - m), max(0, int(y1) - m),
                         min(img_w, int(x2) + m), min(img_h, int(y2) + m))
            ew, eh = self._expect_size_px(cam_state, x2 - x1, y2 - y1)
            expect = (max(0, int(round(cx - ew / 2.0))), max(0, int(round(cy - eh / 2.0))),
                      min(img_w, int(round(cx + ew / 2.0))), min(img_h, int(round(cy + eh / 2.0))))
            # expect dulu: fine detector exact-sync image+rough+expect, ketiganya stamp sama.
            self._fine_expect_pub.publish(self._make_rois_msg(expect, img_stamp, frame_id))
            self._clf_rois_pub.publish(self._make_rois_msg(rough, img_stamp, frame_id))
            self._fine_last_rough = rough
        else:
            self._clf_rois_pub.publish(
                self._make_rois_msg((x1, y1, x2, y2), img_stamp, frame_id))
        if self._roi_refiner != 'fullframe':
            # fullframe: offset dari ROI final di _on_ff_objects
            self._publish_roi_offset((x1 + x2) / 2.0, int(raw_img.width))

    def _finish_cb_map_autoware(self, sel_padded_bbox, sel_tight_bbox, sel_cam_name: str):
        """State dari hasil classifier terakhir + debug image (tiap tick)."""
        # --- Ambil state dari cache (dengan staleness check) ---
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        raw_state, raw_conf = self._classifier.classify_cached(now_sec)

        # Anti-flicker (sama seperti HSV path)
        self._update_committed(raw_state, raw_conf)
        self._publish_state(self._committed_state, self._committed_conf)

        # Debug image: gambar ROI box (tanpa gate overlay karena tidak ada mask)
        if self._enable_debug_image and self._last_frame is not None:
            self._publish_debug_image_map(
                self._last_frame,
                sel_padded_bbox,
                sel_tight_bbox,
                sel_cam_name,
                self._committed_state,
                self._committed_conf,
            )

    # ------------------------------------------------------------------
    # Debug timer callback (timer lambat — debug_rate_hz)
    # ------------------------------------------------------------------

    def _debug_timer_cb(self):
        """
        Timer callback lambat untuk all-camera debug.

        Dipanggil hanya debug_rate_hz kali per detik (default 2 Hz).
        Di sinilah decode cv_bridge + draw + publish dilakukan untuk semua kamera,
        BUKAN di image callback. Ini membatasi beban berat ke:
          debug_rate_hz × num_cameras decode/s  (mis. 2 × 4 = 8/s).

        Frame yang stamp-nya belum berubah sejak tick sebelumnya dilewati
        (tidak ada kerja redundan jika kamera diam atau rate rendah).
        """
        if not self._enabled:
            return
        if self._bridge is None:
            return

        # Nama kamera aktif (untuk pewarnaan bbox)
        selected_cam_name = self._active_cam_name
        self._publish_debug_all_cameras(selected_cam_name)

    # ------------------------------------------------------------------
    # ROI extraction (Fase 1)
    # ------------------------------------------------------------------

    def _get_roi(self, frame: np.ndarray) -> np.ndarray:
        """
        Ambil ROI dari frame sesuai roi_source (Fase 1 path).

        'full'   -> seluruh frame
        'static' -> crop box dari param static_roi
        'map'    -> tidak dipanggil dari path ini (ditangani _publish_cb_map)
        """
        if self._roi_source == 'full':
            return frame

        if self._roi_source == 'static':
            return self._crop_static_roi(frame)

        # fallback unknown (termasuk 'map' jika entah bagaimana sampai sini)
        self.get_logger().warn(
            f'roi_source tidak dikenal di _get_roi: {self._roi_source!r}. Fallback ke full.',
            throttle_duration_sec=10.0,
        )
        return frame

    def _crop_static_roi(self, frame: np.ndarray) -> np.ndarray:
        """
        Crop frame dengan static_roi [x, y, w, h].
        Jika nilai <= 1.0 dianggap fraksi dari dimensi frame.
        Jika nilai > 1.0 dianggap piksel absolut.
        """
        fh, fw = frame.shape[:2]
        roi_vals = self._static_roi
        if len(roi_vals) < 4:
            self.get_logger().warn(
                'static_roi harus berisi 4 elemen [x, y, w, h]. Fallback ke full.',
                throttle_duration_sec=10.0,
            )
            return frame

        rx, ry, rw, rh = roi_vals[0], roi_vals[1], roi_vals[2], roi_vals[3]

        if max(rx, ry, rw, rh) <= 1.0:
            x1 = int(rx * fw)
            y1 = int(ry * fh)
            x2 = int((rx + rw) * fw)
            y2 = int((ry + rh) * fh)
        else:
            x1 = int(rx)
            y1 = int(ry)
            x2 = int(rx + rw)
            y2 = int(ry + rh)

        x1 = max(0, min(x1, fw - 1))
        y1 = max(0, min(y1, fh - 1))
        x2 = max(x1 + 1, min(x2, fw))
        y2 = max(y1 + 1, min(y2, fh))

        return frame[y1:y2, x1:x2]

    # ------------------------------------------------------------------
    # Anti-flicker smoothing
    # ------------------------------------------------------------------

    def _update_committed(self, raw_state: int, raw_conf: float):
        """
        Commit state baru hanya jika stable_frames terakhir semua sepakat
        AND confidence >= min_confidence.
        """
        self._raw_state_buf.append(raw_state)

        if len(self._raw_state_buf) < self._stable_frames:
            return

        first = self._raw_state_buf[0]
        all_agree = all(s == first for s in self._raw_state_buf)

        if all_agree and raw_conf >= self._min_confidence:
            self._committed_state = first
            self._committed_conf = raw_conf

    # ------------------------------------------------------------------
    # Publish helpers
    # ------------------------------------------------------------------

    def _publish_forced(self):
        """Publish fixed state (mode force/mock)."""
        msg = PedestrianLightState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_front'
        msg.state = self._force_state
        msg.confidence = self._force_confidence
        msg.blocked = False
        msg.light_id = self._reported_light_id()
        self._pub.publish(msg)

    def _publish_roi_offset(self, cx: float, img_w: int):
        """Publish offset horizontal pusat ROI terhadap tengah gambar (-1..+1)."""
        if img_w <= 0:
            return
        half = img_w / 2.0
        self._roi_offset_pub.publish(Float32(data=float((cx - half) / half)))

    def _publish_state(self, state: int, confidence: float):
        """Publish state + confidence ke topic utama."""
        msg = PedestrianLightState()
        msg.header.stamp = self.get_clock().now().to_msg()
        # Gunakan nama kamera aktif sebagai frame_id jika tersedia
        if self._active_cam_name:
            msg.header.frame_id = f'camera_{self._active_cam_name}'
        else:
            msg.header.frame_id = 'camera_front'
        msg.state = state
        msg.confidence = confidence
        if state == STATE_NONE:
            if self._none_since is None:
                self._none_since = self._now_sec()
        else:
            self._none_since = None
        msg.blocked = False
        msg.light_id = 0 if state == STATE_NONE else self._reported_light_id()
        self._pub.publish(msg)

    # ------------------------------------------------------------------
    # Debug image publishers
    # ------------------------------------------------------------------

    def _publish_debug_image(self, frame: np.ndarray, roi: np.ndarray,
                              state: int, confidence: float):
        """
        Debug image Fase 1: gambar ROI box + label state/conf di atas frame.
        Hanya dipanggil jika enable_debug_image=true dan frame tersedia.
        """
        if self._bridge is None:
            return

        vis = frame.copy()
        fh, fw = vis.shape[:2]

        roi_box = self._get_roi_box(fh, fw)
        if roi_box is not None:
            x1, y1, x2, y2 = roi_box
            cv2.rectangle(vis, (x1, y1), (x2, y2), _state_color(state), 2)

        self._draw_state_label(vis, state, confidence)
        self._publish_vis(vis, frame_id='camera_front')

    def _publish_debug_image_map(self, frame: np.ndarray,
                                  padded_bbox: tuple,
                                  tight_bbox,
                                  cam_name: str,
                                  state: int, confidence: float):
        """
        Debug image Fase 2: gambar padded bbox + tight bbox + gate result.

        padded_bbox : (x1,y1,x2,y2) — kotak longgar yang dicrop ke classifier.
                      Digambar dengan warna state (merah/hijau/biru), garis tebal.
        tight_bbox  : (x1,y1,x2,y2) atau None — kotak ketat proyeksi lampu.
                      Digambar putih tipis di dalam padded_bbox.
        Gate result : jika gate menolak, centroid blob ditandai X kuning;
                      jika gate menerima, centroid ditandai lingkaran hijau muda.
        """
        if self._bridge is None or frame is None:
            return

        vis = frame.copy()

        # --- Gambar padded bbox (ROI yang dikirim ke classifier) ---
        x1, y1, x2, y2 = padded_bbox
        border_color = _state_color(state)
        cv2.rectangle(vis, (x1, y1), (x2, y2), border_color, 2)

        # --- Gambar tight bbox (kotak ketat proyeksi fisik lampu) ---
        if tight_bbox is not None:
            tx1, ty1, tx2, ty2 = tight_bbox
            # Putih tipis = area yang lampu SEHARUSNYA berada
            cv2.rectangle(vis, (tx1, ty1), (tx2, ty2), (255, 255, 255), 1)

        # --- Gambar centroid blob + hasil gate ---
        gate_accepted, gate_reason, centroid_in_roi = self._last_gate_result
        if centroid_in_roi is not None:
            # Konversi centroid dari koordinat ROI ke koordinat image
            cx_img = centroid_in_roi[0] + x1
            cy_img = centroid_in_roi[1] + y1
            if gate_accepted:
                # Centroid diterima: lingkaran hijau muda
                cv2.circle(vis, (cx_img, cy_img), 5, (100, 255, 100), 2)
            else:
                # Centroid ditolak: X kuning — ini objek yang di-gate
                cv2.line(vis, (cx_img - 6, cy_img - 6), (cx_img + 6, cy_img + 6),
                         (0, 220, 220), 2)
                cv2.line(vis, (cx_img + 6, cy_img - 6), (cx_img - 6, cy_img + 6),
                         (0, 220, 220), 2)
                # Teks alasan penolakan di bawah padded bbox
                cv2.putText(
                    vis, f'REJECTED: {gate_reason}',
                    (x1, min(y2 + 14, vis.shape[0] - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 220, 220), 1, cv2.LINE_AA
                )

        # --- Label kamera + way_id ---
        light_info = ''
        if self._active_light is not None:
            mid = self._active_light.midpoint
            light_info = (
                f' way={self._active_light.way_id}'
                f' mid=({mid[0]:.1f},{mid[1]:.1f},{mid[2]:.1f})'
            )
        cam_label = f'cam:{cam_name}{light_info}'
        cv2.putText(
            vis, cam_label,
            (x1, max(y1 - 8, 12)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, border_color, 1, cv2.LINE_AA
        )

        self._draw_state_label(vis, state, confidence)
        self._publish_vis(vis, frame_id=f'camera_{cam_name}')

    def _draw_state_label(self, vis: np.ndarray, state: int, confidence: float):
        """Gambar label state/confidence di pojok kiri atas vis."""
        state_name = _STATE_NAMES.get(state, str(state))
        label = f'{state_name} ({confidence:.2f})'

        color_map = {
            STATE_NONE: (200, 200, 200),
            STATE_RED: (0, 0, 255),
            STATE_GREEN: (0, 255, 0),
            STATE_COUNTDOWN_GREEN: (0, 200, 100),
            STATE_COUNTDOWN_BLANK: (200, 200, 0),
        }
        text_color = color_map.get(state, (255, 255, 255))

        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.7
        thickness = 2
        (tw, th), baseline = cv2.getTextSize(label, font, font_scale, thickness)
        tx, ty = 10, 30
        cv2.rectangle(vis, (tx - 2, ty - th - 4), (tx + tw + 2, ty + baseline),
                      (0, 0, 0), -1)
        cv2.putText(vis, label, (tx, ty), font, font_scale, text_color, thickness,
                    cv2.LINE_AA)

    def _publish_vis(self, vis: np.ndarray, frame_id: str = 'camera_front'):
        """Publish numpy array BGR sebagai ROS Image ke ~/debug/image."""
        try:
            debug_msg = self._bridge.cv2_to_imgmsg(vis, encoding='bgr8')
            debug_msg.header.stamp = self.get_clock().now().to_msg()
            debug_msg.header.frame_id = frame_id
            self._debug_pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().warn(
                f'Debug image publish gagal: {e}',
                throttle_duration_sec=5.0,
            )

    # ------------------------------------------------------------------
    # debug_all_cameras: per-camera annotated debug image
    # (HANYA dipanggil dari _debug_timer_cb — rate-limited ke debug_rate_hz)
    # ------------------------------------------------------------------

    def _publish_debug_all_cameras(self, selected_cam_name: str):
        """
        Untuk setiap kamera yang dikonfigurasi, decode raw msg (LAZY — baru di sini),
        gambar semua lights yang diproyeksikan, dan publish ke ~/debug/<cam>/image.

        Beban berat (cv_bridge decode + draw + encode) di-rate-limit ke debug_rate_hz
        oleh timer pemanggil (_debug_timer_cb). Frame yang stamp-nya belum berubah
        sejak tick sebelumnya dilewati untuk menghindari kerja redundan.

        Warna bbox:
          - Hijau  : kamera ini adalah kamera yang sedang terpilih (active).
          - Cyan   : kamera lain.
        """
        if self._bridge is None:
            return

        for cam_name in self._camera_names:
            cam_state = self._cam_states.get(cam_name)
            pub = self._debug_cam_pubs.get(cam_name)
            if pub is None:
                continue

            # Ambil raw msg terakhir (None jika belum ada frame masuk)
            raw_msg = self._debug_raw.get(cam_name)

            is_selected = (cam_name == selected_cam_name)

            if raw_msg is not None:
                # Skip jika stamp belum berubah sejak terakhir dipublish
                last_stamp = self._debug_last_stamp.get(cam_name)
                cur_stamp = raw_msg.header.stamp
                if (last_stamp is not None
                        and last_stamp.sec == cur_stamp.sec
                        and last_stamp.nanosec == cur_stamp.nanosec):
                    continue  # frame identik, lewati

                # Decode BARU terjadi di sini (lazy) — hanya debug_rate_hz kali/s
                try:
                    frame = self._bridge.imgmsg_to_cv2(raw_msg, desired_encoding='bgr8')
                except Exception as e:
                    self.get_logger().warn(
                        f'[debug_all_cameras] cv_bridge decode gagal ({cam_name}): {e}',
                        throttle_duration_sec=5.0,
                    )
                    continue  # skip kamera ini tick ini

                # Tandai stamp sudah diproses
                self._debug_last_stamp[cam_name] = cur_stamp
            else:
                frame = None  # belum ada frame, gunakan canvas hitam

            # Buat canvas: gunakan frame jika ada, atau canvas hitam dengan ukuran
            # dari camera_info jika tersedia, atau 480x640 default.
            if frame is not None:
                vis = frame.copy()
                fh, fw = vis.shape[:2]
            elif cam_state is not None:
                fw, fh = cam_state.width, cam_state.height
                vis = np.zeros((fh, fw, 3), dtype=np.uint8)
            else:
                vis = np.zeros((480, 640, 3), dtype=np.uint8)
                fh, fw = 480, 640

            # Header info di bagian atas
            self._draw_cam_debug_header(vis, cam_name, is_selected, cam_state)

            if cam_state is None:
                # Belum ada camera_info
                cv2.putText(
                    vis, 'waiting camera_info',
                    (10, 80),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (128, 128, 0), 1, cv2.LINE_AA
                )
                self._publish_vis_to(pub, vis, frame_id=f'camera_{cam_name}')
                continue

            # Proyeksikan semua lights ke kamera ini
            out_of_fov_msgs = []   # list str pesan out-of-FOV

            for light in self._lights:
                self._draw_light_on_cam_debug(
                    vis, light, cam_state, is_selected, out_of_fov_msgs
                )

            # Tampilkan pesan out-of-FOV di sisi kiri bawah header
            y_ofs = 90
            for msg_txt in out_of_fov_msgs:
                cv2.putText(
                    vis, msg_txt,
                    (10, y_ofs),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (180, 130, 50), 1, cv2.LINE_AA
                )
                y_ofs += 16
                if y_ofs > fh - 10:
                    break

            # Downscale jika dikonfigurasi (potong bandwidth publish)
            if self._debug_downscale < 1.0:
                new_w = max(1, int(fw * self._debug_downscale))
                new_h = max(1, int(fh * self._debug_downscale))
                vis = cv2.resize(vis, (new_w, new_h), interpolation=cv2.INTER_LINEAR)

            self._publish_vis_to(pub, vis, frame_id=f'camera_{cam_name}')

    def _draw_cam_debug_header(
        self,
        vis: np.ndarray,
        cam_name: str,
        is_selected: bool,
        cam_state,
    ):
        """
        Gambar header teks di pojok kiri atas vis:
          Line 1: "cam: <name>  [SELECTED]" atau "cam: <name>  [other]"
          Line 2: "tf: OK" atau "TF not available" — cek dengan lookup cepat
        """
        sel_label = 'SELECTED' if is_selected else 'other'
        sel_color = (0, 255, 0) if is_selected else (200, 200, 200)

        header_line1 = f'cam: {cam_name}  [{sel_label}]'

        # Cek tf availability (non-blocking; hasil dari lookup terbaru)
        tf_status = 'TF not available'
        if self._tf_buffer is not None and cam_state is not None:
            try:
                from rclpy.time import Time as RclpyTime
                self._tf_buffer.lookup_transform(
                    cam_state.frame_id, 'map', RclpyTime()
                )
                tf_status = 'tf: OK'
            except Exception:
                tf_status = 'TF not available'

        # Banner abu-abu (filled rect 0..72px, warna 30,30,30) DIHAPUS atas permintaan user.
        # Teks header digambar langsung di atas gambar tanpa background.
        # CATATAN: banner ini cuma overlay debug — TIDAK pernah memengaruhi klasifikasi
        # (classifier baca ROI dari frame RAW, bukan dari gambar debug ini).
        cv2.putText(
            vis, header_line1, (10, 22),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, sel_color, 1, cv2.LINE_AA
        )
        cv2.putText(
            vis, tf_status, (10, 46),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5,
            (0, 220, 0) if tf_status == 'tf: OK' else (0, 80, 220),
            1, cv2.LINE_AA
        )
        lights_count = f'lights in map: {len(self._lights)}'
        cv2.putText(
            vis, lights_count, (10, 66),
            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (160, 160, 160), 1, cv2.LINE_AA
        )

    def _draw_light_on_cam_debug(
        self,
        vis: np.ndarray,
        light,
        cam_state: 'CameraState',
        is_selected: bool,
        out_of_fov_msgs: list,
    ):
        """
        Proyeksikan satu light ke kamera cam_state dan gambar hasilnya di vis.

        - Jika titik di belakang kamera (tf OK tapi Z<=0): tambah pesan "behind".
        - Jika bbox None tapi midpoint terproyeksikan: gambar dot + pesan "off-frame".
        - Jika bbox valid: gambar bbox + dot + label.
        - Warna bbox:
            selected camera  -> _state_color(committed_state) — merah/hijau/biru
            non-selected     -> abu-abu netral (128,128,128) + label "(not classified)"
        """
        fh, fw = vis.shape[:2]
        # Selected: warna mencerminkan committed detection state.
        # Non-selected: abu-abu netral — tidak ada klasifikasi yang berjalan di sini.
        if is_selected:
            box_color = _state_color(self._committed_state)
        else:
            box_color = (128, 128, 128)
        dot_color = (0, 180, 255)   # oranye cerah untuk dot proyeksi midpoint

        mid = light.midpoint

        # Proyeksikan midpoint untuk mendapatkan (u,v,depth)
        mid_result = project_point(
            mid,
            cam_state.K,
            cam_state.frame_id,
            self._tf_buffer,
            stamp=None,
            dist=cam_state.dist,
        )

        if mid_result is None:
            # Tidak bisa lookup tf ATAU titik di belakang kamera
            out_of_fov_msgs.append(
                f'way {light.way_id}: out-of-FOV (behind/tf-fail)'
            )
            return

        u_mid, v_mid, depth = mid_result

        # Gambar dot midpoint (bahkan jika off-frame, clamp ke tepi)
        dot_u = int(np.clip(u_mid, 0, fw - 1))
        dot_v = int(np.clip(v_mid, 0, fh - 1))
        cv2.circle(vis, (dot_u, dot_v), 4, dot_color, -1)

        # Hitung padded_bbox dan tight_bbox (memakai light_roi_in_camera)
        # tight_box_height_scale diteruskan agar debug image mencerminkan
        # kotak yang lebih tinggi (sama persis yang dipakai classifier + gate).
        padded_bbox, tight_bbox = light_roi_in_camera(
            light,
            cam_state.K,
            cam_state.frame_id,
            fw,
            fh,
            self._tf_buffer,
            self._roi_margin_px,
            self._light_radius_m,
            self._tight_box_height_scale,
            dist=cam_state.dist,
        )

        label = (
            f'way={light.way_id} '
            f'mid=({mid[0]:.1f},{mid[1]:.1f},{mid[2]:.1f}) '
            f'depth={depth:.1f}m'
        )
        if not is_selected:
            label += ' (not classified)'

        if padded_bbox is None:
            # Midpoint terproyeksikan tapi tidak ada titik dalam FOV image
            out_of_fov_msgs.append(
                f'way {light.way_id}: (u,v)=({u_mid:.0f},{v_mid:.0f}) off-frame'
            )
            return

        x1, y1, x2, y2 = padded_bbox
        # Padded bbox — warna sesuai state (selected) atau abu (non-selected)
        cv2.rectangle(vis, (x1, y1), (x2, y2), box_color, 2)

        # Tight bbox — selalu putih tipis agar terlihat terpisah dari padded
        if tight_bbox is not None:
            tx1, ty1, tx2, ty2 = tight_bbox
            cv2.rectangle(vis, (tx1, ty1), (tx2, ty2), (255, 255, 255), 1)

        # Label di atas bbox (tapi tidak di bawah header — shift jika perlu)
        label_y = max(y1 - 6, 80)
        cv2.putText(
            vis, label,
            (x1, label_y),
            cv2.FONT_HERSHEY_SIMPLEX, 0.38, box_color, 1, cv2.LINE_AA
        )

        # Dot midpoint di dalam bbox (ulang digambar supaya di atas rectangle)
        cv2.circle(vis, (dot_u, dot_v), 4, dot_color, -1)

    # ------------------------------------------------------------------
    # Publish helper per-camera publisher
    # ------------------------------------------------------------------

    def _publish_vis_to(self, pub, vis: np.ndarray, frame_id: str = ''):
        """Publish numpy array BGR ke publisher tertentu (bukan hanya _debug_pub)."""
        if self._bridge is None:
            return
        try:
            debug_msg = self._bridge.cv2_to_imgmsg(vis, encoding='bgr8')
            debug_msg.header.stamp = self.get_clock().now().to_msg()
            debug_msg.header.frame_id = frame_id
            pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().warn(
                f'Per-cam debug image publish gagal ({frame_id}): {e}',
                throttle_duration_sec=5.0,
            )

    def _get_roi_box(self, fh: int, fw: int):
        """
        Kembalikan (x1, y1, x2, y2) piksel dari ROI untuk visualisasi Fase 1.
        None jika full frame atau map mode (ditangani terpisah).
        """
        if self._roi_source in ('full', 'map'):
            return None

        if self._roi_source == 'static':
            roi_vals = self._static_roi
            if len(roi_vals) < 4:
                return None
            rx, ry, rw, rh = roi_vals[0], roi_vals[1], roi_vals[2], roi_vals[3]
            if max(rx, ry, rw, rh) <= 1.0:
                x1 = int(rx * fw)
                y1 = int(ry * fh)
                x2 = int((rx + rw) * fw)
                y2 = int((ry + rh) * fh)
            else:
                x1 = int(rx)
                y1 = int(ry)
                x2 = int(rx + rw)
                y2 = int(ry + rh)
            x1 = max(0, min(x1, fw - 1))
            y1 = max(0, min(y1, fh - 1))
            x2 = max(x1 + 1, min(x2, fw))
            y2 = max(y1 + 1, min(y2, fh))
            return (x1, y1, x2, y2)

        return None


class _SafeExecutor(MultiThreadedExecutor):
    """MultiThreadedExecutor that survives an entity destroyed while its callback is queued.

    rclpy Humble: a ready subscription gets a handler task; if every worker is busy the task
    waits in the pool.  When a service callback (enable=false) destroys that subscription
    before the task runs, the task's take raises InvalidHandle -- AFTER it acquired the
    callback group and BEFORE the code that releases it -- and spin() re-raises it: the node
    died (2026-12-21, 2026-12-24 14:43:54, right after a crossing; the next crossing then had
    no detector).  Catching it around spin() is not enough (the default group would stay
    taken).  Here a destroyed entity is simply "no message / timer not due": the handler then
    releases the group normally and the callback is skipped.
    """

    def _take_subscription(self, sub):
        try:
            return super()._take_subscription(sub)
        except InvalidHandle:
            return None

    def _take_timer(self, tmr):
        try:
            return super()._take_timer(tmr)
        except InvalidHandle:
            return False


def main(args=None):
    rclpy.init(args=args)
    node = PedestrianLightDetectorNode()
    # 2 thread: camera_info (callback group sendiri) jalan walau callback gambar/timer sibuk.
    # Callback lain tetap di default group (mutually exclusive) = urutan sama seperti dulu.
    executor = _SafeExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
