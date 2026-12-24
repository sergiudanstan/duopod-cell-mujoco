"""Synthetic RGB buffers only: no renderer, robot simulation or ffmpeg subprocess."""
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest
import skia

from duopod_mj import render_output


def test_overlay_preserves_background_and_draws_panel_and_text():
    rgb = np.full((160, 660, 3), (10, 20, 30), dtype=np.uint8)
    panel = render_output.draw_overlay(rgb, [])
    drawn = render_output.draw_overlay(rgb, [(26, "Title · example", 26, 20), (64, "Status 42", 20, 40)])
    assert drawn.shape == rgb.shape
    assert drawn.dtype == np.uint8 and drawn.flags.c_contiguous
    assert np.all(rgb == (10, 20, 30))  # input not modified
    assert np.array_equal(drawn[:16], rgb[:16])
    assert np.array_equal(drawn[151:], rgb[151:])
    assert np.array_equal(drawn[:, 641:], rgb[:, 641:])
    # Original panel opacity; allow ±1 for integer rounding differences.
    expected = (np.array((10, 20, 30)) * 40 + 255 * 215) / 255
    assert np.max(np.abs(panel[50, 630] - expected)) <= 1
    assert np.array_equal(panel[16, 16], rgb[16, 16])  # rounded corner
    assert np.count_nonzero(drawn[26:64] != panel[26:64]) > 300
    assert np.count_nonzero(drawn[64:92] != panel[64:92]) > 200


def test_png_encoder_preserves_rgb_channels_and_dimensions():
    rgb = np.array([[[255, 0, 0], [0, 255, 0]], [[0, 0, 255], [3, 5, 7]]], dtype=np.uint8)
    sink = Mock(spec=Path)
    render_output.write_png(sink, rgb)
    sink.write_bytes.assert_called_once()
    payload = sink.write_bytes.call_args.args[0]
    assert payload[:8] == b"\x89PNG\r\n\x1a\n"
    assert payload[24:26] == b"\x08\x02"  # 8-bit RGB, not RGBA or indexed
    decoded = skia.Image.MakeFromEncoded(skia.Data.MakeWithCopy(payload))
    assert (decoded.width(), decoded.height()) == (2, 2)
    rgba = decoded.toarray(colorType=skia.kRGBA_8888_ColorType)
    np.testing.assert_array_equal(rgba[..., :3], rgb)
    assert np.all(rgba[..., 3] == 255)


@pytest.mark.parametrize("img", [np.zeros((2, 2), dtype=np.uint8), np.zeros((2, 2, 3), dtype=np.float32),
                                 np.zeros((2, 2, 4), dtype=np.uint8)])
def test_invalid_pixel_formats_rejected(img):
    with pytest.raises(ValueError, match="uint8 RGB"):
        render_output.draw_overlay(img, [])


def test_video_writer_preserves_format_and_closes(monkeypatch, tmp_path):
    fake = Mock()
    opened = Mock(return_value=fake)
    monkeypatch.setattr(render_output.imageio_ffmpeg, "write_frames", opened)
    frame = np.zeros((2, 4, 3), dtype=np.uint8)
    path = tmp_path / "synthetic.mp4"
    with render_output.video_writer(path, 4, 2, 30) as send:
        send(frame)
    opened.assert_called_once_with(str(path), (4, 2), fps=30, codec="libx264", quality=8,
                                   macro_block_size=1, pix_fmt_in="rgb24", pix_fmt_out="yuv420p")
    assert fake.send.call_count == 2
    assert fake.send.call_args_list[0].args == (None,)
    assert fake.send.call_args_list[1].args[0] is frame
    fake.close.assert_called_once()
    assert not path.exists()


def test_video_writer_closes_after_failure(monkeypatch, tmp_path):
    fake = Mock()
    fake.send.side_effect = (None, RuntimeError("frame failed"))
    monkeypatch.setattr(render_output.imageio_ffmpeg, "write_frames", Mock(return_value=fake))
    with pytest.raises(RuntimeError, match="frame failed"):
        with render_output.video_writer(tmp_path / "not-created.mp4", 4, 2, 30) as send:
            send(np.zeros((2, 4, 3), dtype=np.uint8))
    fake.close.assert_called_once()


def test_original_overlay_status_labels(monkeypatch):
    """The rendering wrapper preserves all status text, using a dummy metadata object."""
    from types import SimpleNamespace
    from tools import render

    draw = Mock(return_value="frame")
    monkeypatch.setattr(render, "draw_overlay", draw)
    metadata = SimpleNamespace(
        d=SimpleNamespace(sensordata=np.array([1., 2.]), time=1.5), sensor={"tqL": 0, "tqR": 1},
        p=SimpleNamespace(ratio=1., eta=1., n_cartons=8), state="holdB", placed=[1], vac=True,
        blade_open=False,
    )
    rgb = np.zeros((2, 4, 3), dtype=np.uint8)
    assert render.overlay(rgb, metadata, "iso") == "frame"
    image, rows = draw.call_args.args
    assert image is rgb
    assert rows == [
        (26, "DuoPod transfer cell · MuJoCo physics", 26, 20),
        (64, "t  1.50 s   robot: belt B drop zone check", 20, 40),
        (92, "placed  1/8   vacuum ON    motor torque M1 +2.00  M2 +1.00 Nm", 20, 40),
        (120, "camera: iso   escapement closed", 20, 90),
    ]
