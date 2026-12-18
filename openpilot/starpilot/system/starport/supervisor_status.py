"""User-facing StarPort connection states and progress labels."""

import math
from pathlib import Path

from openpilot.starpilot.system.starport.bootstrap import NAMES
from openpilot.starpilot.system.starport.frame_source import FrameRequest


STATE_LABELS = {
  "idle": "Off", "connecting_bluetooth": "Connecting to car", "discovering": "Finding Android Auto",
  "rfcomm": "Starting wireless setup", "wifi_start": "Waiting for car", "wifi_info": "Getting car Wi-Fi",
  "joining_wifi": "Joining car Wi-Fi", "connecting_tcp": "Connecting", "authenticating": "Authenticating",
  "negotiating": "Negotiating video", "streaming": "Projecting", "suspended": "Car showing its own screen",
  "backoff": "Retrying", "stopping": "Stopping", "error": "Error",
  "waiting_for_usb": "Plug into the car's USB", "usb_accessory": "Starting USB",
  "waiting_for_ipad": "Open HeadunitPad on the iPad", "waiting_for_tablet": "Open Open Headunit on the tablet",
  "dongle_restart": "Waiting for the dongle to restart",
}
STAGE_STEPS = {"connecting_bluetooth": "Calling it over Bluetooth", "discovering": "Looking up its Android Auto service",
               "rfcomm": "Opening the Android Auto channel"}


def handshake_step(who: str, name: str, values: dict) -> str:
  """A bootstrap event in words for the setup screen, or ""."""
  message = values.get("message")
  if name == "bootstrap_version":
    return f"{who} said hello (protocol {values.get('major')}.{values.get('minor')}); answering it"
  if name == "bootstrap_tx" and message == NAMES[5]:
    return f"Answered; waiting for {who.lower()}'s address"
  if name == "bootstrap_initial_kick":
    return f"{who} has not said hello; asking it to start"
  if name == "bootstrap_start_refused":
    return f"{who} says it is not ready yet"
  if name == "bootstrap_tx" and message == NAMES[2]:
    return "Asking for its Wi-Fi name and password"
  if name == "bootstrap_credentials":
    return f"Got the Wi-Fi details for {values.get('ssid') or 'its network'}"
  if name == "wifi_joining":
    return f"Joining {values.get('ssid') or 'its Wi-Fi'}"
  if name == "wifi_joined":
    return "Joined its Wi-Fi"
  return ""


def unavailable_frame(request: FrameRequest | None, text: str) -> bytes:
  assert request is not None
  try:
    from PIL import Image, ImageDraw, ImageFont
    from openpilot.common.basedir import BASEDIR

    base = Path(BASEDIR) / "openpilot"
    logo_path = base / "selfdrive" / "assets" / "images" / "starpilot_logo.png"
    brand_font_path = base / "starpilot" / "ui" / "assets" / "fonts" / "Sora[wght].ttf"  # the logo wordmark's font
    fallback_font_path = base / "selfdrive" / "assets" / "fonts" / "Inter-Black.ttf"  # if Sora cannot be set to weight 800

    bg_color = (10, 10, 22, 255)  # Cosmic void #0a0a16
    canvas = Image.new("RGBA", (request.width, request.height), bg_color)

    # Text is drawn at 4x and shrunk: at car-screen sizes Sora's round letters (S, a, o) dip about half a
    # pixel below the baseline, which renders as a 1 px step and makes the bottoms look crooked.
    supersample = 4
    font_size = max(18, min(64, int(request.height * 0.06)))
    try:
      font = ImageFont.truetype(str(brand_font_path), font_size * supersample)
      font.set_variation_by_axes([800])
    except Exception:
      font = None
    try:
      font = font or ImageFont.truetype(str(fallback_font_path), font_size * supersample)
    except Exception:
      font, supersample = ImageFont.load_default(), 1

    bbox = font.getbbox(text)
    text_w = math.ceil((bbox[2] - bbox[0]) / supersample)
    text_h = math.ceil((bbox[3] - bbox[1]) / supersample)

    gap = max(12, int(request.height * 0.04))
    target_logo_h = int(min(request.height * 0.42, request.width * 0.35))
    visible_top, visible_h = 0, request.height
    if request.content_top not in (None, request.margin_h // 2, request.margin_h - request.margin_h // 2):
      visible_top, visible_h = request.content_top, request.height - request.margin_h  # uneven margins: center in what the car shows

    if logo_path.exists() and target_logo_h > 20:
      logo = Image.open(logo_path).convert("RGBA")
      logo_w = int(logo.width * (target_logo_h / logo.height))
      logo_resized = logo.resize((logo_w, target_logo_h), Image.Resampling.LANCZOS)
      total_h = target_logo_h + gap + text_h
      start_y = visible_top + max(8, (visible_h - total_h) // 2)
      logo_x = (request.width - logo_w) // 2
      canvas.paste(logo_resized, (logo_x, int(start_y)), logo_resized)
      text_y = start_y + target_logo_h + gap
    else:
      text_y = visible_top + (visible_h - text_h) // 2

    text_x = (request.width - text_w) // 2
    layer = Image.new("RGBA", ((text_w + 1) * supersample, (text_h + 1) * supersample), (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer)
    origin = (-bbox[0], -bbox[1])
    draw.text((origin[0] + supersample, origin[1] + supersample), text, font=font, fill=(30, 20, 50, 180))  # 1 px shadow
    draw.text(origin, text, font=font, fill=(250, 248, 255, 255))
    layer = layer.resize((text_w + 1, text_h + 1), Image.Resampling.LANCZOS)
    canvas.alpha_composite(layer, (int(text_x), int(text_y)))
    return canvas.tobytes()
  except Exception:
    try:
      import cv2
      import numpy as np
      image = np.zeros((request.height, request.width, 4), np.uint8)
      image[..., 3] = 255
      scale = request.height / 480
      size = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, max(1, int(2 * scale)))[0]
      cv2.putText(image, text, ((request.width - size[0]) // 2, (request.height + size[1]) // 2), cv2.FONT_HERSHEY_SIMPLEX,
                  scale, (255, 255, 255, 255), max(1, int(2 * scale)), cv2.LINE_AA)
      return image.tobytes()
    except Exception:
      return bytes(request.width * request.height * 4)
