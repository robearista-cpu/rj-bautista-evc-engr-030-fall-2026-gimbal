import unittest
import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from geometry import GimbalGeometry, LIMITS
from rendering import DisplayPose, LiveCanvas


class DisplayPoseTests(unittest.TestCase):
    def test_interpolates_without_extrapolating_or_wrapping_servo_travel(self):
        pose = DisplayPose()
        np.testing.assert_equal(pose.update(100, -80, 90, (90,90), 0), [-80,90])
        np.testing.assert_allclose(pose.update(200, 260, 100, (90,90), .1), [-80,90])
        np.testing.assert_allclose(pose.update(200, 260, 100, (90,90), .15), [90,95])
        np.testing.assert_allclose(pose.update(200, 260, 100, (90,90), 2), [260,100])

    def test_release_reconnect_reboot_and_new_centers_discard_old_motion(self):
        pose = DisplayPose()
        pose.update(1000, 90, 90, (90,90), 0)
        pose.update(1100, 150, 150, (90,90), .1)
        pose.clear()
        np.testing.assert_equal(pose.update(1200, 20, 40, (90,90), .15), [20,40])
        np.testing.assert_equal(pose.update(50, 90, 95, (90,95), .2), [90,95])
        np.testing.assert_equal(pose.update(150, 75, 80, (75,80), .3), [75,80])


class CachedDrawingTests(unittest.TestCase):
    def test_cached_mesh_matches_full_draw_after_pose_camera_and_size_changes(self):
        fig = Figure(figsize=(6,4),dpi=80)
        canvas = FigureCanvasAgg(fig)
        scene = fig.add_subplot(121,projection='3d')
        scene.set(xlim=LIMITS[0],ylim=LIMITS[1],zlim=LIMITS[2])
        model = GimbalGeometry()
        faces,colors = model.mesh()
        mesh = Poly3DCollection(faces,facecolors=colors)
        scene.add_collection3d(mesh)
        graph = fig.add_subplot(122)
        graph.set(xlim=(-15,0),ylim=(-180,180))
        line, = graph.plot([],[],label='Yaw')
        legend = graph.legend(framealpha=1)
        live = LiveCanvas(canvas,[mesh,scene.title,line,*graph.spines.values()],[legend])
        for index,(pan,tilt) in enumerate(((90,90),(37,203),(180,-50))):
            faces,colors = model.mesh(pan,tilt)
            mesh.set_verts(faces)
            mesh.set_facecolors(colors)
            scene.title.set_text(f'Pan {pan}')
            line.set_data([-15,-7,0],[0,100,pan])
            if index == 2:
                fig.set_size_inches(7,5)
                scene.view_init(elev=35,azim=-20)
                canvas.draw()  # rotation/resize events request a full draw in Tk
            live.draw()
            cached = np.array(canvas.buffer_rgba())
            # Reference rendering uses the normal Matplotlib artist pipeline.
            canvas.mpl_disconnect(next(cid for cid,ref in canvas.callbacks.callbacks['draw_event'].items()
                                       if ref() == live.on_draw))
            for artist in live.artists:
                artist.set_animated(False)
            canvas.draw()
            reference = np.array(canvas.buffer_rgba())
            np.testing.assert_array_equal(cached,reference)
            for artist in live.artists:
                artist.set_animated(True)
            canvas.mpl_connect('draw_event',live.on_draw)
            live.invalidate()
            canvas.draw()


if __name__ == '__main__':
    unittest.main()
