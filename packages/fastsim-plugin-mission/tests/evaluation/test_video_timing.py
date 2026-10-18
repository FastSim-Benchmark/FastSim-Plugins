"""A replay frame must not reveal outcomes or boundaries that occur later."""

from PIL import Image, ImageFont

from fastsim_plugin_mission.evaluation.video import draw_frame, outcome_for_frame

STAGES = [
    ("pick_mug", "拿杯过程", 0.0, 10.0),
    ("carry_to_machine", "携杯导航过程", 10.0, 20.0),
    ("place_on_tray", "放置过程", 20.0, 30.0),
    ("approach_button", "接近按钮过程", 30.0, 40.0),
    ("press_button", "按钮按动过程", 40.0, 50.0),
]


def test_terminal_result_waits_for_its_evidence():
    success = {"status": "success"}
    failure = {"status": "failed", "failure": {"code": "MODEL_INFERENCE_ERROR"}}
    incomplete = {"status": "incomplete", "failure": {"code": "STAGES_INCOMPLETE"}}

    assert outcome_for_frame(success, 49.99, STAGES, is_last_rgb=False) is None
    assert outcome_for_frame(success, 50.0, STAGES, is_last_rgb=False) is success
    assert outcome_for_frame(failure, 49.99, STAGES, is_last_rgb=False) is None
    assert outcome_for_frame(failure, 49.99, STAGES, is_last_rgb=True) is failure
    assert outcome_for_frame(incomplete, 49.99, STAGES, is_last_rgb=False) is None
    assert outcome_for_frame(incomplete, 49.99, STAGES, is_last_rgb=True) is incomplete
    assert outcome_for_frame(success, 51.0, [*STAGES[:-1], (*STAGES[-1][:3], None)], is_last_rgb=True) is None


def test_early_frame_has_no_future_timeline_marks():
    font_path = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font = ImageFont.truetype(font_path, 34)
    small = ImageFont.truetype(font_path, 22)
    images = [Image.new("RGB", (640, 360), "#000000") for _ in range(3)]
    frame = draw_frame(images, 5.0, STAGES, font, small, 1, 100.0, {})

    # At t=5 only the first horizontal progress is visible. A later boundary
    # at t=50 and the future horizontal continuation cannot be drawn yet.
    assert frame.getpixel((1045, 735)) == (16, 23, 35)
    assert frame.getpixel((900, 925)) == (44, 62, 81)
    assert frame.getpixel((1280, 80)) == (41, 59, 80)  # 评测进行中


def test_outcome_banner_uses_only_visible_result():
    font_path = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font = ImageFont.truetype(font_path, 34)
    small = ImageFont.truetype(font_path, 22)
    images = [Image.new("RGB", (640, 360), "#000000") for _ in range(3)]
    failure = {"status": "failed", "failure": {"code": "MODEL_INFERENCE_ERROR"}}
    early = draw_frame(images, 20.0, STAGES, font, small, 1, 100.0, {}, outcome=None)
    last = draw_frame(images, 20.0, STAGES, font, small, 1, 100.0, {}, outcome=failure)

    assert early.getpixel((1280, 80)) == (41, 59, 80)
    assert last.getpixel((1280, 80)) == (138, 48, 48)
