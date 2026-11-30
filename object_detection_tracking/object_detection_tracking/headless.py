"""Helpers that let every node in this package run with or without a GUI.

All OpenCV windows are opt-in (parameter ``show_window`` / ``display``,
default False).  Even when a window is requested, it is silently disabled
if no X11/Wayland display is reachable or OpenCV was built without HighGUI,
so a node can never crash just because it was started over SSH, from a
systemd service or inside a container.
"""

import os

import cv2


def display_available() -> bool:
    """Return True if an X11 or Wayland display is advertised."""
    return bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


def resolve_gui(node, requested: bool) -> bool:
    """Return whether the node should open windows, logging if we refuse."""
    if requested and not display_available():
        node.get_logger().warn(
            'GUI window requested but no DISPLAY/WAYLAND_DISPLAY is set; '
            'running headless (annotated frames are still published as a topic).')
        return False
    return bool(requested)


def safe_imshow(node, window: str, frame) -> bool:
    """Show a frame; return False (and log once) if the GUI is unusable."""
    try:
        cv2.imshow(window, frame)
        return (cv2.waitKey(1) & 0xFF) != 27  # Esc closes the window
    except cv2.error as e:
        node.get_logger().warn(f'OpenCV GUI unavailable ({e}); running headless.')
        return False


def close_windows():
    """Destroy OpenCV windows, ignoring builds without HighGUI."""
    try:
        cv2.destroyAllWindows()
    except cv2.error:
        pass
