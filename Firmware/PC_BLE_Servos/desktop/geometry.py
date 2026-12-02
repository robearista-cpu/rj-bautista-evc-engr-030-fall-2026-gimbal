"""Separated gimbal solids and their pan/tilt transforms, in display units."""
from dataclasses import dataclass
import numpy as np
from matplotlib.colors import to_rgb
from protocol import camera_rotation

PIVOT = np.array([0., 0., 1.45])
LIMITS = ((-1.5, 1.5), (-1.5, 1.5), (-.35, 2.65))
BOX_CORNERS = np.array([[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],
                        [-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]],dtype=float)
BOX_FACES = ((0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7))


@dataclass
class Part:
    name: str
    vertices: np.ndarray
    faces: tuple
    frame: str
    color: str


def box(name, size, center, frame, color):
    return Part(name,BOX_CORNERS*np.array(size)/2+center,BOX_FACES,frame,color)


def arrow_tip(name, start, end, radius, z, frame, color):
    vertices = np.array([[start,-radius,z-radius],[start,radius,z-radius],
                         [start,radius,z+radius],[start,-radius,z+radius],[end,0,z]])
    return Part(name,vertices,((0,3,2,1),(0,1,4),(1,2,4),(2,3,4),(3,0,4)),frame,color)


class GimbalGeometry:
    def __init__(self):
        # Pan rotates the entire fork and the tilt motor housing. Only the
        # camera and its shaft rotate in elevation, about the raised pivot.
        self.parts = [
            box('base',(1.40,1.30,.22),(0,0,-.11),'fixed','#647787'),
            box('pan_motor',(.62,.62,.28),(0,0,.14),'pan','#1592a5'),
            box('pan_hub',(.78,.86,.08),(0,0,.32),'pan','#91a5b4'),
            box('fork_bridge',(.38,1.20,.08),(0,0,.40),'pan','#91a5b4'),
            box('fork_left',(.18,.16,1.15),(0,.52,1.015),'pan','#91a5b4'),
            box('fork_right',(.18,.16,1.15),(0,-.52,1.015),'pan','#91a5b4'),
            box('tilt_motor',(.50,.32,.46),(0,.76,PIVOT[2]),'pan','#ecaa38'),
            box('left_axle',(.12,.19,.12),(0,.345,0),'tilt','#586d7b'),
            box('right_axle',(.12,.19,.12),(0,-.345,0),'tilt','#586d7b'),
            box('camera',(.84,.50,.42),(.12,0,0),'tilt','#233e59'),
            box('lens',(.18,.28,.28),(.63,0,0),'tilt','#60d2cc'),
            box('direction_stem',(.17,.026,.026),(.825,0,0),'tilt','#d74c52'),
            arrow_tip('direction_tip',.91,.98,.052,0,'tilt','#d74c52'),
            box('forward_stem',(.34,.025,.025),(.95,0,-.25),'fixed','#91a0ac'),
            arrow_tip('forward_tip',1.12,1.30,.045,-.25,'fixed','#91a0ac'),
        ]
        # Build face topology, colors and normals once. Pad triangles with their
        # last vertex so all faces can be transformed in a single NumPy batch.
        self.groups = {}
        light = np.array([-.35,-.45,.82])
        self.light = light/np.linalg.norm(light)
        for frame in ('fixed', 'pan', 'tilt'):
            faces, colors = [], []
            for part in self.parts:
                if part.frame != frame:
                    continue
                for indices in part.faces:
                    face = part.vertices[list(indices)]
                    if len(face) == 3:
                        face = np.concatenate((face, face[-1:]))
                    faces.append(face)
                    colors.append(to_rgb(part.color))
            faces = np.array(faces)
            normals = np.cross(faces[:,1]-faces[:,0], faces[:,2]-faces[:,0])
            normals /= np.linalg.norm(normals,axis=1)[:,None]
            self.groups[frame] = (faces, normals, np.array(colors))

    def transformed(self, pan, tilt, centers=(90,90), visible=True):
        rotation = np.array(camera_rotation(pan,tilt,*centers))
        pan_rotation = np.array(camera_rotation(pan,centers[1],*centers))
        result = []
        for part in self.parts:
            if part.frame != 'fixed' and not visible:
                continue
            vertices = part.vertices
            if part.frame == 'pan':
                vertices = vertices @ pan_rotation.T
            elif part.frame == 'tilt':
                vertices = vertices @ rotation.T + PIVOT
            result.append((part,vertices))
        return result

    def mesh(self, pan=90, tilt=90, centers=(90,90), visible=True):
        faces, colors = [], []
        for frame,(vertices,normals,rgb) in self.groups.items():
            if frame != 'fixed':
                if not visible:
                    continue
                rotation = np.array(camera_rotation(pan,centers[1] if frame=='pan' else tilt,*centers))
                vertices = vertices @ rotation.T
                normals = normals @ rotation.T
                if frame == 'tilt':
                    vertices = vertices + PIVOT
            faces.append(vertices)
            colors.append(rgb*(.76+.24*(normals @ self.light))[:,None])
        # One collection lets the renderer sort ALL faces against one another.
        # Separate collections sort entire boxes, causing false intersections.
        return np.concatenate(faces),np.concatenate(colors)
