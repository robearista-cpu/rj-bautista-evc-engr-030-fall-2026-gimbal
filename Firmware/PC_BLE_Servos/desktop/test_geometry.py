import unittest
from itertools import combinations
import numpy as np
from geometry import GimbalGeometry, LIMITS, PIVOT, BOX_FACES
from protocol import camera_rotation


def intersect_boxes(a,b):
    # Separating-axis test for oriented boxes. Touching mount faces are allowed.
    edges_a = [a[i]-a[0] for i in (1,3,4)]
    edges_b = [b[i]-b[0] for i in (1,3,4)]
    axes = edges_a+edges_b+[np.cross(x,y) for x in edges_a for y in edges_b]
    for axis in axes:
        length = np.linalg.norm(axis)
        if length < 1e-10:
            continue
        axis = axis/length
        pa,pb = a@axis,b@axis
        if min(pa.max(),pb.max())-max(pa.min(),pb.min()) <= 1e-8:
            return False
    return True


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.model = GimbalGeometry()

    def test_boxes_clear_each_other_through_full_rotation(self):
        # A full turn also covers custom center positions and extended endpoints.
        for pan in (0,45,90,135):
            for tilt in range(-90,271,5):
                boxes = [(p,v) for p,v in self.model.transformed(pan,tilt) if p.faces == BOX_FACES]
                for (a,av),(b,bv) in combinations(boxes,2):
                    self.assertFalse(intersect_boxes(av,bv),(pan,tilt,a.name,b.name))

    def test_entire_model_and_pointer_fit_plot_at_every_angle(self):
        bounds = np.array(LIMITS)
        for pan in range(-90,271,15):
            for tilt in range(-90,271,5):
                vertices = np.concatenate([v for _,v in self.model.transformed(pan,tilt)])
                self.assertTrue(np.all(vertices > bounds[:,0]),(pan,tilt))
                self.assertTrue(np.all(vertices < bounds[:,1]),(pan,tilt))

    def test_tilt_housing_stays_on_fork_camera_pivots_at_axle(self):
        zero = {p.name:v for p,v in self.model.transformed(120,90)}
        tilted = {p.name:v for p,v in self.model.transformed(120,180)}
        np.testing.assert_allclose(zero['tilt_motor'],tilted['tilt_motor'])
        np.testing.assert_allclose(zero['fork_left'],tilted['fork_left'])
        self.assertFalse(np.allclose(zero['camera'],tilted['camera']))
        local = next(p.vertices for p in self.model.parts if p.name=='camera')
        rotation = np.array(camera_rotation(120,180))
        np.testing.assert_allclose(tilted['camera'],local@rotation.T+PIVOT)

    def test_lost_pose_only_leaves_fixed_base_and_forward_reference(self):
        parts = self.model.transformed(90,90,visible=False)
        self.assertEqual([p.name for p,_ in parts],['base','forward_stem','forward_tip'])

    def test_faces_are_planar_and_have_finite_colors(self):
        faces,colors = self.model.mesh(37,203)
        self.assertEqual(len(faces),len(colors))
        self.assertTrue(np.isfinite(colors).all())
        for face in faces:
            normal = np.cross(face[1]-face[0],face[2]-face[0])
            self.assertGreater(np.linalg.norm(normal),0)
            self.assertTrue(np.allclose((face-face[0])@normal,0))


if __name__ == '__main__':
    unittest.main()
