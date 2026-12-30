"""Embedded, interactive robot views for the UR5 simulator.

Two rendering backends share the same orbit camera model:

* :class:`NativeRobotView` reparents PyBullet's hardware-OpenGL GUI window into
  the Tkinter window on Linux/X11.  This gives full-resolution, anti-aliased
  rendering at display refresh rate, with contact shadows and a smooth camera.
* :class:`RobotView` is a portable fallback that renders frames with PyBullet's
  ``DIRECT`` client into a Tkinter canvas.  It uses hardware EGL rendering when
  available, scales frames smoothly with Pillow, and skips unchanged frames.

Both views support the same mouse controls:

    - left drag: orbit around the target
    - right/middle drag: pan the target
    - mouse wheel: zoom in / out
    - double click: reset the camera
    - pick mode: a left click (without dragging) selects a point on a horizontal
      plane through a given Z height and reports it through the pick callback
"""

from __future__ import annotations

import math
import os
import time
import tkinter as tk
from tkinter import ttk
from typing import Iterable, Sequence

import numpy as np
import pybullet as bullet

try:  # Pillow gives fast, smooth upscaling in the software-rendered fallback.
    from PIL import Image, ImageTk
except Exception:  # pragma: no cover - optional dependency
    Image = None  # type: ignore[assignment]
    ImageTk = None  # type: ignore[assignment]

try:  # Xlib is only needed on X11 for the native OpenGL window embedding.
    from Xlib import X, display as _x_display
    from Xlib.error import XError as _XError
except Exception:  # pragma: no cover - optional dependency / non-X11 platform
    X = None  # type: ignore[assignment]
    _x_display = None  # type: ignore[assignment]
    _XError = Exception  # type: ignore[assignment,misc]


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


# ---------------------------------------------------------------------------
# X11 helpers for embedding PyBullet's native OpenGL window
# ---------------------------------------------------------------------------
def native_embedding_available() -> bool:
    """Return ``True`` when native PyBullet window embedding can be used."""
    return (
        _x_display is not None
        and X is not None
        and bool(os.environ.get("DISPLAY"))
    )


def _walk_x11_windows(window, visit) -> None:
    """Depth-first walk over the X11 window tree."""
    visit(window)
    try:
        children = window.query_tree().children
    except Exception:
        return
    for child in children:
        _walk_x11_windows(child, visit)


def _is_pybullet_client_window(window) -> bool:
    try:
        name = window.get_wm_name()
    except Exception:
        name = None
    if isinstance(name, bytes):
        name = name.decode("utf-8", errors="ignore")
    if not isinstance(name, str) or "Bullet Physics" not in name:
        return False
    # Mutter/GNOME wraps client windows in a separate decoration window with
    # the same title; only the actual client window should be reparented.
    try:
        wm_class = window.get_wm_class()
    except Exception:
        wm_class = None
    if wm_class and "mutter" in str(wm_class[0]).lower():
        return False
    return True


def _find_pybullet_window(display_obj, ignore_ids: set[int], timeout: float = 3.0):
    """Find the newly created PyBullet GUI client window on ``display_obj``."""
    deadline = time.monotonic() + timeout
    root = display_obj.screen().root
    while time.monotonic() < deadline:
        matches = []

        def collect(window) -> None:
            if not _is_pybullet_client_window(window):
                return
            if int(window.id) not in ignore_ids:
                matches.append(window)

        _walk_x11_windows(root, collect)
        if matches:
            return matches[0]
        time.sleep(0.02)
    raise RuntimeError("PyBullet GUI window was not found on the X display.")


def preload_egl_renderer(client_id: int) -> bool:
    """Load PyBullet's EGL hardware renderer for ``client_id``.

    The EGL plugin only keeps track of visual shapes that exist when it is
    loaded.  Call this right after connecting a ``DIRECT`` client and before
    loading the scene, otherwise every frame is a blank background.
    """
    try:
        import importlib.util

        spec = importlib.util.find_spec("eglRenderer")
        if spec is None or not spec.origin:
            return False
        try:
            plugin = bullet.loadPlugin(
                spec.origin,
                "_eglRendererPlugin",
                physicsClientId=client_id,
            )
        except TypeError:
            plugin = bullet.loadPlugin(spec.origin, "_eglRendererPlugin")
        return plugin >= 0
    except Exception:
        return False


def list_pybullet_windows() -> set[int]:
    """Return the X11 IDs of existing PyBullet GUI windows in this process."""
    if not native_embedding_available():
        return set()
    display_obj = None
    try:
        display_obj = _x_display.Display()
        found: set[int] = set()

        def collect(window) -> None:
            if _is_pybullet_client_window(window):
                found.add(int(window.id))

        _walk_x11_windows(display_obj.screen().root, collect)
        return found
    except Exception:
        return set()
    finally:
        if display_obj is not None:
            try:
                display_obj.close()
            except Exception:
                pass


def hide_pybullet_windows(ignore_ids: Iterable[int] = ()) -> None:
    """Unmap newly opened PyBullet windows until they are embedded in Tk."""
    if not native_embedding_available():
        return
    ignored = {int(window_id) for window_id in ignore_ids}
    display_obj = None
    try:
        display_obj = _x_display.Display()

        def hide(window) -> None:
            if _is_pybullet_client_window(window) and int(window.id) not in ignored:
                try:
                    window.unmap()
                except Exception:
                    pass

        _walk_x11_windows(display_obj.screen().root, hide)
        display_obj.sync()
    except Exception:
        pass
    finally:
        if display_obj is not None:
            try:
                display_obj.close()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Fallback canvas view (PyBullet DIRECT client)
# ---------------------------------------------------------------------------
class RobotView(ttk.Frame):
    """Resizable Tkinter canvas with an orbitable PyBullet camera image.

    This fallback works on any platform supported by PyBullet and Tkinter.
    The native :class:`NativeRobotView` is preferred when available.
    """

    # Pixel budgets for the internal render image.  The static budget paints
    # a sharp image (usually at full display resolution); the interactive
    # budget keeps dragging and robot motion fluid, then the view repaints at
    # full quality when the scene settles.
    _NORMAL_PIXEL_BUDGET = 1_200_000
    _INTERACTIVE_PIXEL_BUDGET = 150_000
    _MAX_UPSCALE = 8

    _ORBIT_SENSITIVITY = 0.40  # degrees per pixel
    _ZOOM_STEP = 0.88
    _MIN_DISTANCE = 0.35
    _MAX_DISTANCE = 5.0
    _MIN_PITCH = -85.0
    _MAX_PITCH = 85.0
    _CLICK_SLOP_PX = 4
    _SHIFT_STATE_MASK = 0x0001

    def __init__(
        self,
        parent,
        *,
        width: int = 880,
        height: int = 660,
        eye: tuple[float, float, float] = (1.22, -1.22, 1.01),
        target: tuple[float, float, float] = (0.05, 0.0, 0.50),
        up: tuple[float, float, float] = (0.0, 0.0, 1.0),
        fov: float = 45.0,
        on_pick=None,
    ) -> None:
        super().__init__(parent)
        self.width = int(width)
        self.height = int(height)
        if self.width <= 0 or self.height <= 0:
            raise ValueError("RobotView width and height must be positive.")
        if not math.isfinite(float(fov)) or not 0.0 < float(fov) < 180.0:
            raise ValueError("fov must be between 0 and 180 degrees.")

        self._fov = float(fov)
        self._up = tuple(float(value) for value in up)

        # Orbit camera state derived from the initial eye/target pair.
        target_arr = np.asarray(target, dtype=float)
        offset = np.asarray(eye, dtype=float) - target_arr
        distance = float(np.linalg.norm(offset))
        if distance <= 1e-9:
            raise ValueError("eye and target must be distinct points.")
        horizontal = math.hypot(float(offset[0]), float(offset[1]))
        self._default_camera = {
            "target": tuple(float(value) for value in target_arr),
            "yaw": math.degrees(math.atan2(float(offset[1]), float(offset[0]))),
            "pitch": _clamp(
                math.degrees(math.atan2(float(offset[2]), horizontal)),
                self._MIN_PITCH,
                self._MAX_PITCH,
            ),
            "distance": _clamp(distance, self._MIN_DISTANCE, self._MAX_DISTANCE),
        }
        self._camera = dict(self._default_camera)

        # Revision counter: bumped whenever the rendered image must refresh.
        self._camera_revision = 0
        self._rendered_revision = -1
        self._rendered_scene_key: object | None = None
        self._rendered_size: tuple[int, int] | None = None
        self._rendered_low_res: bool | None = None

        self._drag_mode: str | None = None
        self._last_mouse: tuple[int, int] = (0, 0)
        self._press_origin: tuple[int, int] = (0, 0)
        self._dragged = False
        self._low_res = False
        self._pick_mode = False
        self._on_pick = on_pick

        # Rendering backend state (selected lazily on the first render).
        self._egl_checked = False
        self._egl_available = False
        self._renderer = bullet.ER_TINY_RENDERER
        self._tk_photo = None
        self._tk_photo_size: tuple[int, int] | None = None

        self._canvas = tk.Canvas(
            self,
            width=self.width,
            height=self.height,
            background="#1b1f24",
            highlightthickness=0,
        )
        self._canvas.grid(row=0, column=0, sticky="nsew")
        self.grid_rowconfigure(0, weight=1)
        self.grid_columnconfigure(0, weight=1)

        self._image_id = self._canvas.create_image(
            self.width // 2,
            self.height // 2,
            anchor="center",
            image=None,
        )
        self._hint_bg_id = self._canvas.create_rectangle(
            0, 0, 0, 0, fill="#111827", outline="", tags="hint"
        )
        self._hint_id = self._canvas.create_text(
            14,
            self.height - 12,
            anchor="sw",
            text=self._hint_text(),
            fill="#f1f5f9",
            font=("TkDefaultFont", -7),
            tags="hint",
        )
        self._position_hint(self.width, self.height)
        self._photo: tk.PhotoImage | None = None
        self._canvas.bind("<Configure>", self._on_configure)
        self._bind_mouse_controls()

        # Populate matrices immediately so callers/tests can inspect them before
        # the first paint.
        self._update_camera_matrices(self.width, self.height)

    # ------------------------------------------------------------------
    # Public properties and camera controls
    # ------------------------------------------------------------------
    @property
    def native(self) -> bool:
        """Whether this view uses the native embedded OpenGL window."""
        return False

    @property
    def camera_target(self) -> tuple[float, float, float]:
        return self._camera["target"]

    @property
    def camera_distance(self) -> float:
        return float(self._camera["distance"])

    @property
    def camera_yaw(self) -> float:
        return float(self._camera["yaw"])

    @property
    def camera_pitch(self) -> float:
        return float(self._camera["pitch"])

    def reset_view(self) -> None:
        """Restore the default camera position and orientation."""
        self._camera = dict(self._default_camera)
        self._mark_camera_changed()

    def orbit(self, delta_yaw: float, delta_pitch: float) -> None:
        """Rotate the camera around the target by the given degrees."""
        self._camera["yaw"] = (
            float(self._camera["yaw"]) + float(delta_yaw) + 180.0
        ) % 360.0 - 180.0
        self._camera["pitch"] = _clamp(
            float(self._camera["pitch"]) + float(delta_pitch),
            self._MIN_PITCH,
            self._MAX_PITCH,
        )
        self._mark_camera_changed()

    def zoom(self, factor: float) -> None:
        """Scale the camera distance by ``factor`` (<1 zooms in)."""
        if not math.isfinite(factor) or factor <= 0.0:
            return
        self._camera["distance"] = _clamp(
            float(self._camera["distance"]) * float(factor),
            self._MIN_DISTANCE,
            self._MAX_DISTANCE,
        )
        self._mark_camera_changed()

    def pan(self, delta_right: float, delta_up: float) -> None:
        """Pan the camera target in the camera plane (world metres)."""
        eye, target = self._eye_and_target()
        forward = target - eye
        norm = float(np.linalg.norm(forward))
        if norm <= 1e-9:
            return
        forward /= norm
        right = np.cross(forward, np.asarray(self._up, dtype=float))
        right_norm = float(np.linalg.norm(right))
        if right_norm <= 1e-9:
            return
        right /= right_norm
        camera_up = np.cross(right, forward)
        # Move the target opposite to the cursor motion so the scene follows
        # the drag ("grab and pan").
        shift = (-right * float(delta_right) + camera_up * float(delta_up))
        new_target = target + shift
        self._camera["target"] = tuple(float(value) for value in new_target)
        self._mark_camera_changed()

    def pan_by_pixels(self, dx: float, dy: float) -> None:
        """Pan using mouse pixel deltas scaled to the current view depth."""
        _, display_h = self._display_size()
        # Half the visible vertical extent at the target plane.
        half_height = float(self._camera["distance"]) * math.tan(
            math.radians(self._fov) / 2.0
        )
        metres_per_pixel = 2.0 * half_height / max(1, display_h)
        self.pan(dx * metres_per_pixel, dy * metres_per_pixel)

    def apply_camera(self, client_id: int) -> None:
        """Apply the camera to a native PyBullet view before rendering."""
        return None

    # ------------------------------------------------------------------
    # Mouse target picking (screen point -> world point on a Z plane)
    # ------------------------------------------------------------------
    @property
    def pick_mode(self) -> bool:
        """Whether a single left click picks a point instead of doing nothing."""
        return self._pick_mode

    def set_pick_mode(self, enabled: bool) -> None:
        """Enable or disable click-to-pick mode."""
        self._pick_mode = bool(enabled)
        if self._canvas is None:
            return
        try:
            self._canvas.configure(
                cursor="crosshair" if self._pick_mode else "arrow"
            )
        except tk.TclError:
            pass
        self._canvas.itemconfigure(self._hint_id, text=self._hint_text())
        width, height = self._display_size()
        self._position_hint(width, height)

    def set_pick_callback(self, callback) -> None:
        """Set ``callback(x, y)`` invoked for picking clicks on this view."""
        self._on_pick = callback

    def _hint_text(self) -> str:
        prefix = "Click: pick target  ·  " if self._pick_mode else ""
        return (
            prefix
            + "Drag: rotate  ·  Right-drag: pan  ·  Wheel: zoom  ·  "
            "Double-click: reset view"
        )

    def _dispatch_pick(self, x: int, y: int) -> None:
        if self._on_pick is not None:
            self._on_pick(float(x), float(y))

    def screen_ray(self, x: float, y: float) -> tuple[np.ndarray, np.ndarray]:
        """Return the world-space ``(origin, direction)`` of a view pixel."""
        width, height = self._display_size()
        if width <= 1 or height <= 1:
            raise ValueError("Robot view has no size yet.")
        eye, target = self._eye_and_target()
        forward = target - eye
        forward_norm = float(np.linalg.norm(forward))
        if forward_norm <= 1e-9:
            raise ValueError("Camera position and target coincide.")
        forward /= forward_norm
        right = np.cross(forward, np.asarray(self._up, dtype=float))
        right_norm = float(np.linalg.norm(right))
        if right_norm <= 1e-9:
            raise ValueError("Camera up vector is parallel to view direction.")
        right /= right_norm
        camera_up = np.cross(right, forward)

        aspect = float(width) / float(height)
        ndc_x = 2.0 * float(x) / float(width) - 1.0
        ndc_y = 1.0 - 2.0 * float(y) / float(height)
        half_height = math.tan(math.radians(self._fov) / 2.0)
        direction = (
            forward
            + right * (ndc_x * aspect * half_height)
            + camera_up * (ndc_y * half_height)
        )
        norm = float(np.linalg.norm(direction))
        if not math.isfinite(norm) or norm <= 1e-12:
            raise ValueError("Could not compute a view ray.")
        return eye, direction / norm

    def pick_point(
        self, x: float, y: float, *, plane_z: float = 0.0
    ) -> tuple[float, float, float] | None:
        """Intersect the view ray at pixel ``(x, y)`` with plane ``Z=plane_z``.

        Returns a world-space ``(x, y, z)`` point, or ``None`` when the ray
        does not hit the plane in front of the camera (for example the sky).
        """
        try:
            plane_height = float(plane_z)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(plane_height):
            return None
        try:
            origin, direction = self.screen_ray(x, y)
        except (ValueError, np.linalg.LinAlgError):
            return None
        dz = float(direction[2])
        if abs(dz) < 1e-9:
            return None
        distance = (plane_height - float(origin[2])) / dz
        if not math.isfinite(distance) or distance <= 0.0:
            return None
        point = origin + distance * direction
        if not np.all(np.isfinite(point)):
            return None
        return (float(point[0]), float(point[1]), float(point[2]))

    def _bind_mouse_controls(self) -> None:
        canvas = self._canvas
        canvas.bind("<ButtonPress-1>", self._on_orbit_start)
        canvas.bind("<B1-Motion>", self._on_orbit_drag)
        canvas.bind("<ButtonRelease-1>", self._on_drag_end)
        canvas.bind("<Double-Button-1>", self._on_double_click)

        canvas.bind("<ButtonPress-2>", self._on_pan_start)
        canvas.bind("<B2-Motion>", self._on_pan_drag)
        canvas.bind("<ButtonRelease-2>", self._on_drag_end)

        canvas.bind("<ButtonPress-3>", self._on_pan_start)
        canvas.bind("<B3-Motion>", self._on_pan_drag)
        canvas.bind("<ButtonRelease-3>", self._on_drag_end)

        canvas.bind("<MouseWheel>", self._on_mouse_wheel)
        canvas.bind("<Button-4>", self._on_mouse_wheel)
        canvas.bind("<Button-5>", self._on_mouse_wheel)

    def _focus_window(self) -> None:
        try:
            self.winfo_toplevel().focus_set()
        except tk.TclError:
            pass

    def _on_orbit_start(self, event) -> str | None:
        self._focus_window()
        self._drag_mode = "orbit"
        self._press_origin = (int(event.x), int(event.y))
        self._dragged = False
        self._last_mouse = (int(event.x), int(event.y))
        self._set_low_res(True)
        self._canvas.configure(cursor="fleur")
        return "break"

    def _on_pan_start(self, event) -> str | None:
        self._focus_window()
        self._drag_mode = "pan"
        self._press_origin = (int(event.x), int(event.y))
        self._dragged = True
        self._last_mouse = (int(event.x), int(event.y))
        self._set_low_res(True)
        self._canvas.configure(cursor="fleur")
        return "break"

    def _on_orbit_drag(self, event) -> str | None:
        if self._drag_mode != "orbit":
            return None
        x, y = int(event.x), int(event.y)
        if max(
            abs(x - self._press_origin[0]),
            abs(y - self._press_origin[1]),
        ) > self._CLICK_SLOP_PX:
            self._dragged = True
        dx = x - self._last_mouse[0]
        dy = y - self._last_mouse[1]
        self._last_mouse = (x, y)
        if dx or dy:
            self.orbit(
                -dx * self._ORBIT_SENSITIVITY,
                -dy * self._ORBIT_SENSITIVITY,
            )
        return "break"

    def _on_pan_drag(self, event) -> str | None:
        if self._drag_mode != "pan":
            return None
        dx = int(event.x) - self._last_mouse[0]
        dy = int(event.y) - self._last_mouse[1]
        self._last_mouse = (int(event.x), int(event.y))
        if dx or dy:
            self.pan_by_pixels(dx, dy)
        return "break"

    def _on_drag_end(self, event) -> str | None:
        if self._drag_mode is None:
            return None
        was_orbit = self._drag_mode == "orbit"
        self._drag_mode = None
        try:
            self._canvas.configure(
                cursor="crosshair" if self._pick_mode else "arrow"
            )
        except tk.TclError:
            pass
        self._set_low_res(False)
        if was_orbit and not self._dragged:
            try:
                button = int(getattr(event, "num", 1))
            except (TypeError, ValueError):
                button = 1
            state = int(getattr(event, "state", 0) or 0)
            shift_held = bool(state & self._SHIFT_STATE_MASK)
            if button == 1 and (self._pick_mode or shift_held):
                self._dispatch_pick(int(event.x), int(event.y))
        self._dragged = False
        return "break"

    def _on_double_click(self, _event) -> str | None:
        self._drag_mode = None
        self._dragged = False
        self._set_low_res(False)
        try:
            self._canvas.configure(
                cursor="crosshair" if self._pick_mode else "arrow"
            )
        except tk.TclError:
            pass
        self.reset_view()
        return "break"

    def _on_mouse_wheel(self, event) -> str | None:
        if getattr(event, "num", None) == 4:
            direction = 1
        elif getattr(event, "num", None) == 5:
            direction = -1
        else:
            delta = float(getattr(event, "delta", 0.0))
            if delta == 0.0:
                return "break"
            direction = 1 if delta > 0 else -1
        factor = self._ZOOM_STEP if direction > 0 else 1.0 / self._ZOOM_STEP
        self.zoom(factor)
        return "break"

    def _set_low_res(self, value: bool) -> None:
        if self._low_res != value:
            self._low_res = value
            self._mark_camera_changed()

    def _mark_camera_changed(self) -> None:
        self._camera_revision += 1

    def _on_configure(self, event) -> None:
        if event.width <= 1 or event.height <= 1:
            return
        self._canvas.coords(self._image_id, event.width / 2.0, event.height / 2.0)
        self._position_hint(event.width, event.height)
        self._mark_camera_changed()

    def _position_hint(self, _width: int, height: int) -> None:
        self._canvas.coords(self._hint_id, 14, height - 12)
        self._canvas.tag_raise(self._hint_id)
        bbox = self._canvas.bbox(self._hint_id)
        if bbox is not None:
            x1, y1, x2, y2 = bbox
            self._canvas.coords(self._hint_bg_id, x1 - 6, y1 - 3, x2 + 6, y2 + 3)
            self._canvas.tag_raise(self._hint_id)

    # ------------------------------------------------------------------
    # Rendering
    # ------------------------------------------------------------------
    def _display_size(self) -> tuple[int, int]:
        width = int(self._canvas.winfo_width())
        height = int(self._canvas.winfo_height())
        if width <= 1 or height <= 1:
            return self.width, self.height
        return width, height

    def _render_size(self, low_res: bool) -> tuple[int, int, int]:
        """Choose ``(render_width, render_height, integer_zoom)``."""
        display_w, display_h = self._display_size()
        budget = (
            self._INTERACTIVE_PIXEL_BUDGET
            if low_res
            else self._NORMAL_PIXEL_BUDGET
        )
        if Image is not None and ImageTk is not None:
            pixels = max(1, display_w * display_h)
            scale = min(1.0, math.sqrt(budget / pixels))
            render_w = max(1, min(display_w, int(round(display_w * scale))))
            render_h = max(1, min(display_h, int(round(display_h * scale))))
            return render_w, render_h, 1

        # Without Pillow, Tk can only zoom by an integer factor.
        zoom = 1
        while zoom < self._MAX_UPSCALE:
            render_w = max(1, math.ceil(display_w / zoom))
            render_h = max(1, math.ceil(display_h / zoom))
            if render_w * render_h <= budget:
                return render_w, render_h, zoom
            zoom += 1
        return (
            max(1, math.ceil(display_w / zoom)),
            max(1, math.ceil(display_h / zoom)),
            zoom,
        )

    def _ensure_renderer(self, client_id: int) -> None:
        if self._egl_checked:
            return
        self._egl_checked = True
        if preload_egl_renderer(client_id):
            self._egl_available = True
            self._renderer = bullet.ER_BULLET_HARDWARE_OPENGL
        else:
            self._egl_available = False
            self._renderer = bullet.ER_TINY_RENDERER

    def _capture_frame(self, client_id: int, width: int, height: int):
        """Capture an RGBA frame, falling back to software rendering on error."""
        kwargs = {
            "renderer": self._renderer,
            "flags": bullet.ER_NO_SEGMENTATION_MASK,
            "physicsClientId": client_id,
        }
        try:
            return bullet.getCameraImage(
                width, height, self._view_matrix, self._projection_matrix, **kwargs
            )
        except Exception:
            if self._renderer != bullet.ER_TINY_RENDERER:
                self._egl_available = False
                self._renderer = bullet.ER_TINY_RENDERER
                return bullet.getCameraImage(
                    width,
                    height,
                    self._view_matrix,
                    self._projection_matrix,
                    renderer=self._renderer,
                    physicsClientId=client_id,
                )
            # Very old builds may not accept the segmentation flag.
            return bullet.getCameraImage(
                width,
                height,
                self._view_matrix,
                self._projection_matrix,
                renderer=self._renderer,
                physicsClientId=client_id,
            )

    def _eye_and_target(self) -> tuple[np.ndarray, np.ndarray]:
        target = np.asarray(self._camera["target"], dtype=float)
        yaw = math.radians(float(self._camera["yaw"]))
        pitch = math.radians(float(self._camera["pitch"]))
        distance = float(self._camera["distance"])
        offset = np.array(
            [
                math.cos(pitch) * math.cos(yaw),
                math.cos(pitch) * math.sin(yaw),
                math.sin(pitch),
            ],
            dtype=float,
        )
        eye = target + distance * offset
        return eye, target

    def _update_camera_matrices(self, render_w: int, render_h: int) -> None:
        eye, target = self._eye_and_target()
        self._view_matrix = bullet.computeViewMatrix(
            cameraEyePosition=[float(v) for v in eye],
            cameraTargetPosition=[float(v) for v in target],
            cameraUpVector=[float(v) for v in self._up],
        )
        self._projection_matrix = bullet.computeProjectionMatrixFOV(
            fov=self._fov,
            aspect=render_w / max(1, render_h),
            nearVal=0.05,
            farVal=10.0,
        )

    def render(
        self,
        client_id: int,
        *,
        scene_key: Sequence[float] | None = None,
        moving: bool = False,
        force: bool = False,
    ) -> bool:
        """Capture one camera frame from ``client_id`` and display it.

        ``scene_key`` identifies the simulated robot state (normally the joint
        angles).  When it and the camera are unchanged since the last frame,
        the expensive render is skipped.  ``moving`` requests the faster
        interactive render used while the robot is in motion.  Returns ``True``
        when a new frame was rendered.
        """
        display_w, display_h = self._display_size()
        if scene_key is None:
            # Callers without a scene key expect a fresh frame every call.
            effective_key: object = object()
        else:
            effective_key = tuple(float(value) for value in scene_key)

        low_res = self._low_res or bool(moving)
        size_key = (display_w, display_h)
        if (
            not force
            and effective_key == self._rendered_scene_key
            and self._camera_revision == self._rendered_revision
            and self._rendered_size == size_key
            and self._rendered_low_res == low_res
        ):
            return False

        self._ensure_renderer(client_id)
        render_w, render_h, zoom = self._render_size(low_res)
        self._update_camera_matrices(render_w, render_h)
        image = self._capture_frame(client_id, render_w, render_h)
        raw = bytes(image[2])

        if Image is not None and ImageTk is not None:
            pil_image = Image.frombuffer(
                "RGBA", (render_w, render_h), raw, "raw", "RGBA", 0, 1
            ).convert("RGB")
            if (render_w, render_h) != (display_w, display_h):
                pil_image = pil_image.resize(
                    (display_w, display_h), Image.Resampling.BICUBIC
                )
            if (
                self._tk_photo is None
                or self._tk_photo_size != (display_w, display_h)
            ):
                self._tk_photo = ImageTk.PhotoImage(
                    pil_image, master=self._canvas
                )
                self._tk_photo_size = (display_w, display_h)
            else:
                self._tk_photo.paste(pil_image)
            photo = self._tk_photo
        else:
            rgba = np.frombuffer(raw, dtype=np.uint8).reshape(
                render_h, render_w, 4
            )
            rgb = np.ascontiguousarray(rgba[:, :, :3]).tobytes()
            # Tkinter can load binary PPM directly without Pillow.
            header = f"P6\n{render_w} {render_h}\n255\n".encode("ascii")
            photo = tk.PhotoImage(
                data=header + rgb, format="PPM", master=self._canvas
            )
            if zoom > 1:
                photo = photo.zoom(zoom, zoom)

        self._photo = photo
        self._canvas.itemconfigure(self._image_id, image=photo)
        self._canvas.coords(
            self._image_id, display_w / 2.0, display_h / 2.0
        )
        self._canvas.delete("message")
        self._rendered_scene_key = effective_key
        self._rendered_revision = self._camera_revision
        self._rendered_size = size_key
        self._rendered_low_res = low_res
        return True

    def show_message(self, message: str) -> None:
        """Show a placeholder text while no camera frame is available."""
        display_w, display_h = self._display_size()
        self._canvas.delete("message")
        self._canvas.create_text(
            display_w // 2,
            display_h // 2,
            text=message,
            fill="#d8dee9",
            font=("TkDefaultFont", 11),
            tags="message",
        )


# ---------------------------------------------------------------------------
# Native OpenGL view embedded into the Tkinter window (Linux/X11)
# ---------------------------------------------------------------------------
class NativeRobotView(RobotView):
    """Hardware-rendered PyBullet GUI view reparented into a Tkinter frame.

    PyBullet's GUI client renders with OpenGL at the window size, with
    anti-aliasing and shadows.  Its window is made a child of this frame, and
    a transparent input-only X11 window on top captures mouse navigation.
    Dragging follows the cursor directly, while wheel zoom and reset ease to
    their target camera for smooth transitions.
    """

    # PyBullet's debug camera has a wider field of view (~90 deg) than the
    # fallback view (45 deg).  Scaling the camera distance preserves the same
    # apparent framing and makes pixel-to-world panning equivalent.
    _NATIVE_DISTANCE_SCALE = 0.42
    _POLL_INTERVAL_MS = 8
    _DOUBLE_CLICK_SECONDS = 0.35
    _CLICK_SLOP_PX = 6
    _RESET_DURATION_SECONDS = 0.32
    _ZOOM_SMOOTH_RATE = 18.0

    def __init__(
        self,
        parent,
        *,
        width: int = 880,
        height: int = 760,
        **kwargs,
    ) -> None:
        super().__init__(parent, width=width, height=height, **kwargs)

        # Keep the close-up view usable on the native camera as well.
        self._MIN_DISTANCE = 0.65
        self._MAX_DISTANCE = 8.0

        # The image canvas is not needed; remove it so only the native child
        # window (and the input overlay) lives in this frame.
        self._canvas.destroy()
        self._canvas = None  # type: ignore[assignment]

        self._native_client: int | None = None
        self._native_window = None
        self._input_window = None
        self._x_display_obj = None
        self._poll_job: str | None = None
        self._native_destroyed = False
        self._native_drag_mode: str | None = None
        self._native_last_mouse: tuple[int, int] = (0, 0)
        self._native_press_origin: tuple[int, int] = (0, 0)
        self._native_dragged = False
        self._native_click_suppressed = False
        self._last_click_time = -1.0
        self._last_click_pos: tuple[int, int] = (0, 0)

        # Eased camera state.  The base class keeps the requested camera in
        # ``_camera``; native drawing uses ``_display_camera`` so zoom and
        # reset can transition smoothly without delaying direct drags.
        self._camera_change_kind = "direct"
        self._display_camera = self._copy_camera(self._camera)
        self._camera_dirty = False
        self._reset_animation: tuple[dict, float] | None = None
        self._zoom_animating = False
        self._last_poll_time = time.monotonic()

        self.bind("<Configure>", self._on_native_configure, add="+")
        self.bind("<Destroy>", self._on_native_destroy, add="+")

    @property
    def native(self) -> bool:
        return True

    @staticmethod
    def _copy_camera(camera: dict) -> dict:
        return {
            "target": tuple(float(value) for value in camera["target"]),
            "yaw": float(camera["yaw"]),
            "pitch": float(camera["pitch"]),
            "distance": float(camera["distance"]),
        }

    # ------------------------------------------------------------------
    # Camera changes (direct orbit/pan, eased zoom/reset)
    # ------------------------------------------------------------------
    def reset_view(self) -> None:
        self._camera_change_kind = "reset"
        try:
            super().reset_view()
        finally:
            self._camera_change_kind = "direct"

    def orbit(self, delta_yaw: float, delta_pitch: float) -> None:
        self._camera_change_kind = "orbit"
        try:
            super().orbit(delta_yaw, delta_pitch)
        finally:
            self._camera_change_kind = "direct"

    def pan(self, delta_right: float, delta_up: float) -> None:
        self._camera_change_kind = "pan"
        try:
            super().pan(delta_right, delta_up)
        finally:
            self._camera_change_kind = "direct"

    def zoom(self, factor: float) -> None:
        self._camera_change_kind = "zoom"
        try:
            super().zoom(factor)
        finally:
            self._camera_change_kind = "direct"

    def _mark_camera_changed(self) -> None:
        super()._mark_camera_changed()
        if not hasattr(self, "_display_camera"):
            return
        kind = self._camera_change_kind
        if kind == "reset":
            self._zoom_animating = False
            self._reset_animation = (
                self._copy_camera(self._display_camera),
                time.monotonic(),
            )
        elif kind == "zoom":
            self._reset_animation = None
            self._zoom_animating = True
            self._display_camera["target"] = tuple(
                float(value) for value in self._camera["target"]
            )
            self._display_camera["yaw"] = float(self._camera["yaw"])
            self._display_camera["pitch"] = float(self._camera["pitch"])
            # Leave distance here; the poll loop eases it toward the target.
        else:
            self._reset_animation = None
            self._zoom_animating = False
            self._display_camera = self._copy_camera(self._camera)
        self._camera_dirty = True

    def _advance_camera_animation(self, dt: float) -> bool:
        """Advance eased camera transitions and return whether it changed."""
        changed = self._camera_dirty
        self._camera_dirty = False

        if self._reset_animation is not None:
            start, started = self._reset_animation
            target = self._camera
            display = self._display_camera
            duration = max(1e-3, self._RESET_DURATION_SECONDS)
            t = min(1.0, max(0.0, (time.monotonic() - started) / duration))
            ease = 1.0 - (1.0 - t) ** 3
            yaw_delta = (
                (float(target["yaw"]) - float(start["yaw"]) + 180.0) % 360.0
            ) - 180.0
            display["yaw"] = (
                float(start["yaw"]) + yaw_delta * ease + 180.0
            ) % 360.0 - 180.0
            display["pitch"] = float(start["pitch"]) + (
                float(target["pitch"]) - float(start["pitch"])
            ) * ease
            start_distance = max(1e-6, float(start["distance"]))
            target_distance = max(1e-6, float(target["distance"]))
            display["distance"] = start_distance * (
                target_distance / start_distance
            ) ** ease
            display["target"] = tuple(
                float(a) + (float(b) - float(a)) * ease
                for a, b in zip(start["target"], target["target"])
            )
            changed = True
            if t >= 1.0:
                self._display_camera = self._copy_camera(target)
                self._reset_animation = None
        elif self._zoom_animating:
            target_distance = float(self._camera["distance"])
            current_distance = float(self._display_camera["distance"])
            factor = 1.0 - math.exp(-self._ZOOM_SMOOTH_RATE * max(0.0, dt))
            new_distance = current_distance + (
                target_distance - current_distance
            ) * factor
            if abs(new_distance - target_distance) < 1e-4:
                new_distance = target_distance
                self._zoom_animating = False
            if abs(new_distance - current_distance) > 1e-9:
                self._display_camera["distance"] = new_distance
                changed = True
        return changed

    # ------------------------------------------------------------------
    # Attachment / geometry
    # ------------------------------------------------------------------
    def attach(
        self,
        client_id: int,
        *,
        ignore_window_ids: Iterable[int] = (),
    ) -> None:
        """Reparent the PyBullet GUI window for ``client_id`` into this frame."""
        if self._native_window is not None:
            return
        if not native_embedding_available():
            raise RuntimeError("Native X11 embedding is not available.")

        display_obj = None
        native_window = None
        input_window = None
        try:
            display_obj = _x_display.Display()
            native_window = _find_pybullet_window(
                display_obj, {int(value) for value in ignore_window_ids}
            )

            # Detach from the window manager and reparent into the Tk frame.
            native_window.unmap()
            display_obj.sync()
            time.sleep(0.02)
            native_window.change_attributes(override_redirect=1)

            self.update_idletasks()
            host_w, host_h = self._display_size()
            native_window.reparent(int(self.winfo_id()), 0, 0)
            native_window.configure(
                x=0,
                y=0,
                width=host_w,
                height=host_h,
                border_width=0,
            )
            native_window.map()

            # Transparent input-only overlay: catches mouse navigation events
            # without interfering with PyBullet's own GLFW event handling or
            # the visual output of the OpenGL child window.
            host_x11 = display_obj.create_resource_object(
                "window", int(self.winfo_id())
            )
            mask = (
                X.ButtonPressMask
                | X.ButtonReleaseMask
                | X.ButtonMotionMask
            )
            input_window = host_x11.create_window(
                0,
                0,
                host_w,
                host_h,
                0,
                0,
                window_class=X.InputOnly,
                visual=X.CopyFromParent,
                override_redirect=1,
                event_mask=mask,
            )
            input_window.map()
            display_obj.sync()

            self._x_display_obj = display_obj
            self._native_window = native_window
            self._input_window = input_window
            self._native_client = int(client_id)
        except Exception:
            if display_obj is not None:
                # The native window belongs to PyBullet and is destroyed when
                # the caller disconnects that client; only remove our overlay.
                if input_window is not None:
                    try:
                        input_window.destroy()
                    except Exception:
                        pass
                try:
                    display_obj.sync()
                except Exception:
                    pass
                try:
                    display_obj.close()
                except Exception:
                    pass
            self._x_display_obj = None
            self._native_window = None
            self._input_window = None
            self._native_client = None
            raise

        self._display_camera = self._copy_camera(self._camera)
        self._reset_animation = None
        self._zoom_animating = False
        self._camera_dirty = False
        self._last_poll_time = time.monotonic()
        self._resize_native_windows(host_w, host_h)
        self._poll_job = self.after(
            self._POLL_INTERVAL_MS, self._poll_native_events
        )
        self.apply_camera(self._native_client)

    def screen_ray(self, x: float, y: float) -> tuple[np.ndarray, np.ndarray]:
        """Unproject a view pixel using PyBullet's actual debug camera matrices."""
        if self._native_client is not None:
            try:
                camera = bullet.getDebugVisualizerCamera(
                    physicsClientId=self._native_client
                )
                view = np.asarray(camera[2], dtype=float).reshape(4, 4).T
                projection = np.asarray(camera[3], dtype=float).reshape(4, 4).T
                width, height = self._display_size()
                if width <= 1 or height <= 1:
                    raise ValueError("Robot view has no size yet.")
                ndc_x = 2.0 * float(x) / float(width) - 1.0
                ndc_y = 1.0 - 2.0 * float(y) / float(height)
                inverse = np.linalg.inv(projection @ view)
                near_h = inverse @ np.array([ndc_x, ndc_y, -1.0, 1.0])
                far_h = inverse @ np.array([ndc_x, ndc_y, 1.0, 1.0])
                if abs(float(near_h[3])) < 1e-12 or abs(float(far_h[3])) < 1e-12:
                    raise ValueError("Degenerate camera projection.")
                near = near_h[:3] / near_h[3]
                far = far_h[:3] / far_h[3]
                direction = far - near
                norm = float(np.linalg.norm(direction))
                if not np.all(np.isfinite(near)) or not math.isfinite(norm):
                    raise ValueError("Invalid camera matrices.")
                if norm <= 1e-12:
                    raise ValueError("Degenerate camera ray.")
                return near, direction / norm
            except Exception:
                pass
        return super().screen_ray(x, y)

    def apply_camera(self, client_id: int) -> None:
        """Push the displayed orbit camera state to PyBullet's visualizer."""
        if self._native_client is None and client_id is None:
            return
        camera = self._display_camera
        try:
            # PyBullet's debug camera uses a different convention than our
            # orbit model: its yaw is measured from -Y and a positive pitch
            # places the camera below the target.  Convert so both backends
            # show the same view.
            pybullet_yaw = (float(camera["yaw"]) + 90.0 + 180.0) % 360.0 - 180.0
            bullet.resetDebugVisualizerCamera(
                cameraDistance=max(
                    0.05,
                    float(camera["distance"]) * self._NATIVE_DISTANCE_SCALE,
                ),
                cameraYaw=pybullet_yaw,
                cameraPitch=-float(camera["pitch"]),
                cameraTargetPosition=[
                    float(value) for value in camera["target"]
                ],
                physicsClientId=client_id,
            )
        except Exception:
            pass

    def render(
        self,
        client_id: int,
        *,
        scene_key: Sequence[float] | None = None,
        moving: bool = False,
        force: bool = False,
    ) -> bool:
        # The native window paints itself during PyBullet's simulation step.
        # Camera updates are pushed by the X event poll loop (and apply_camera
        # here covers callers that changed the camera before the next poll).
        if self._camera_dirty and self._native_client is not None:
            self.apply_camera(self._native_client)
            self._camera_dirty = False
        return False

    def show_message(self, message: str) -> None:
        del message

    def _display_size(self) -> tuple[int, int]:
        width = int(self.winfo_width())
        height = int(self.winfo_height())
        if width <= 1 or height <= 1:
            return self.width, self.height
        return width, height

    def _resize_native_windows(self, width: int, height: int) -> None:
        if self._x_display_obj is None:
            return
        try:
            for window in (self._native_window, self._input_window):
                if window is not None:
                    window.configure(
                        x=0, y=0, width=width, height=height
                    )
            self._x_display_obj.sync()
            if self._input_window is not None:
                self._input_window.configure(stack_mode=X.Above)
                self._x_display_obj.sync()
        except Exception:
            pass

    def _on_native_configure(self, event) -> None:
        if event.width <= 1 or event.height <= 1:
            return
        self._resize_native_windows(int(event.width), int(event.height))

    # ------------------------------------------------------------------
    # X11 mouse navigation
    # ------------------------------------------------------------------
    def _poll_native_events(self) -> None:
        self._poll_job = None
        if self._native_destroyed or self._x_display_obj is None:
            return
        now = time.monotonic()
        dt = min(0.05, max(0.0, now - self._last_poll_time))
        self._last_poll_time = now
        try:
            display_obj = self._x_display_obj
            while display_obj.pending_events():
                event = display_obj.next_event()
                self._handle_x_event(event)
        except Exception:
            pass
        try:
            if (
                self._camera_dirty
                or self._reset_animation is not None
                or self._zoom_animating
            ):
                if self._advance_camera_animation(dt):
                    self.apply_camera(self._native_client)
        except Exception:
            pass
        if not self._native_destroyed:
            try:
                self._poll_job = self.after(
                    self._POLL_INTERVAL_MS, self._poll_native_events
                )
            except tk.TclError:
                self._poll_job = None

    def _handle_x_event(self, event) -> None:
        etype = event.type
        if etype == X.ButtonPress:
            self._on_x_button_press(event)
        elif etype == X.ButtonRelease:
            self._on_x_button_release(event)
        elif etype == X.MotionNotify:
            self._on_x_motion(event)

    def _focus_for_keys(self) -> None:
        try:
            self.winfo_toplevel().focus_force()
        except tk.TclError:
            pass

    def _on_x_button_press(self, event) -> None:
        self._focus_for_keys()
        detail = int(event.detail)
        x, y = int(event.event_x), int(event.event_y)
        if detail in (4, 5):
            factor = self._ZOOM_STEP if detail == 4 else 1.0 / self._ZOOM_STEP
            self.zoom(factor)
            return
        if detail == 1:
            now = time.monotonic()
            last_x, last_y = self._last_click_pos
            if (
                now - self._last_click_time <= self._DOUBLE_CLICK_SECONDS
                and max(abs(x - last_x), abs(y - last_y))
                <= self._CLICK_SLOP_PX
            ):
                self._native_drag_mode = None
                self._native_click_suppressed = True
                self._native_dragged = True
                self._last_click_time = -1.0
                self.reset_view()
                return
            self._last_click_time = now
            self._last_click_pos = (x, y)
            self._native_drag_mode = "orbit"
            self._native_dragged = False
            self._native_click_suppressed = False
        elif detail in (2, 3):
            self._last_click_time = -1.0
            self._native_drag_mode = "pan"
            self._native_dragged = True
            self._native_click_suppressed = False
        else:
            return
        self._native_last_mouse = (x, y)
        self._native_press_origin = (x, y)

    def _on_x_button_release(self, event) -> None:
        detail = int(event.detail)
        if detail not in (1, 2, 3):
            return
        drag_mode = self._native_drag_mode
        is_click = (
            detail == 1
            and drag_mode == "orbit"
            and not self._native_dragged
            and not self._native_click_suppressed
        )
        self._native_drag_mode = None
        self._native_dragged = False
        self._native_click_suppressed = False
        if not is_click:
            return
        state = int(getattr(event, "state", 0) or 0)
        shift_held = bool(X is not None and state & X.ShiftMask)
        if self._pick_mode or shift_held:
            self._dispatch_pick(int(event.event_x), int(event.event_y))

    def _on_x_motion(self, event) -> None:
        if self._native_drag_mode is None:
            return
        x, y = int(event.event_x), int(event.event_y)
        dx = x - self._native_last_mouse[0]
        dy = y - self._native_last_mouse[1]
        self._native_last_mouse = (x, y)
        if not (dx or dy):
            return
        ox, oy = self._native_press_origin
        if max(abs(x - ox), abs(y - oy)) > self._CLICK_SLOP_PX:
            self._last_click_time = -1.0
            self._native_dragged = True
        if self._native_drag_mode == "orbit":
            self.orbit(
                -dx * self._ORBIT_SENSITIVITY,
                -dy * self._ORBIT_SENSITIVITY,
            )
        elif self._native_drag_mode == "pan":
            self.pan_by_pixels(dx, dy)

    def _on_native_destroy(self, event) -> None:
        if event.widget is not self:
            return
        self._native_destroyed = True
        if self._poll_job is not None:
            try:
                self.after_cancel(self._poll_job)
            except Exception:
                pass
            self._poll_job = None
        self._native_window = None
        self._input_window = None
        if self._x_display_obj is not None:
            try:
                self._x_display_obj.close()
            except Exception:
                pass
            self._x_display_obj = None


__all__ = [
    "NativeRobotView",
    "RobotView",
    "hide_pybullet_windows",
    "list_pybullet_windows",
    "native_embedding_available",
    "preload_egl_renderer",
]
