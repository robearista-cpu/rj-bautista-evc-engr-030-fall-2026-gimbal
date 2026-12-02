"""Display-only animation and cached drawing; never generates servo commands."""
import numpy as np


class DisplayPose:
    """Blend received poses for at most 100 ms, without predicting future motion."""
    def __init__(self):
        self.clear()

    def clear(self):
        self.target = None
        self.key = None
        self.centers = None
        self.started = 0.
        self.duration = .1

    def sample(self, now):
        fraction = max(0., min(1., (now-self.started)/self.duration))
        return self.origin + fraction*(self.target-self.origin)

    def update(self, key, pan, tilt, centers, now):
        target = np.array((pan, tilt), dtype=float)
        centers = tuple(centers)
        if self.target is None or centers != self.centers or key < self.key:
            self.origin = target.copy()
            self.target = target
            self.started = now
        elif key != self.key:
            self.origin = self.sample(now)
            self.duration = max(.02, min(.1, now-self.started))
            self.target = target
            self.started = now
        self.key, self.centers = key, centers
        return self.sample(now)


class LiveCanvas:
    """Cache axes/grid pixels; reproject the shared mesh and redraw live artists."""
    def __init__(self, canvas, artists, overlays=()):
        self.canvas = canvas
        self.artists = artists
        self.overlays = overlays
        self.overlay_pixels = []
        self.background = None
        self.bounds = None
        for artist in artists:
            artist.set_animated(True)
        canvas.mpl_connect('draw_event', self.on_draw)
        canvas.mpl_connect('resize_event', self.invalidate)

    def invalidate(self, event=None):
        self.background = None

    def paint(self):
        for artist in self.artists:
            if artist.get_visible():
                # Axes3D normally does this during a full draw. A cached draw
                # must also sort all mesh faces using the current camera view.
                if hasattr(artist, 'do_3d_projection'):
                    artist.do_3d_projection()
                self.canvas.figure.draw_artist(artist)
        # Opaque legends never change. Restore their cached pixels above traces
        # instead of laying out and rasterizing six legend labels every frame.
        for pixels in self.overlay_pixels:
            self.canvas.restore_region(pixels)

    def on_draw(self, event):
        self.bounds = tuple(self.canvas.figure.bbox.bounds)
        self.background = self.canvas.copy_from_bbox(self.canvas.figure.bbox)
        self.overlay_pixels = [self.canvas.copy_from_bbox(artist.get_window_extent().padded(1))
                               for artist in self.overlays if artist.get_visible()]
        self.paint()

    def draw(self, bbox=None):
        if self.background is None or self.bounds != tuple(self.canvas.figure.bbox.bounds):
            self.canvas.draw()
        else:
            self.canvas.restore_region(self.background)
            self.paint()
            self.canvas.blit(self.canvas.figure.bbox if bbox is None else bbox)
        # Tk's main loop owns event dispatch; flushing here causes reentrant ticks.
