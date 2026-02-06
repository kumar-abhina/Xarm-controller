"""
Visualizer - 3D visualization using MeshCat.
"""
import numpy as np
import os
import pinocchio as pin
from pinocchio.visualize import MeshcatVisualizer

import meshcat.geometry as g
import meshcat.transformations as tf

class Visualizer:
    """
    3D robot visualization using MeshCat.
    
    Opens a browser window showing the robot.
    
    Usage:
        viz = Visualizer()
        viz.display([0, 0.5, -0.5, 0.3, 0])
        print(viz.url)  # Open this URL in browser
    """
    
    def __init__(self, urdf_path=None, open_browser=True):
        """
        Args:
            urdf_path: Path to URDF file
            open_browser: Automatically open browser
        """
        # Find URDF
        if urdf_path is None:
            urdf_path = os.path.join(os.path.dirname(__file__), '..', '..', 'urdf', 'xarm.urdf')
        
        urdf_dir = os.path.dirname(urdf_path)
        
        # Load robot model
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.collision_model = pin.buildGeomFromUrdf(
            self.model, urdf_path, pin.GeometryType.COLLISION, package_dirs=[urdf_dir]
        )
        self.visual_model = pin.buildGeomFromUrdf(
            self.model, urdf_path, pin.GeometryType.VISUAL, package_dirs=[urdf_dir]
        )
        
        # Create visualizer
        self.viz = MeshcatVisualizer(self.model, self.collision_model, self.visual_model)
        self.viz.initViewer(open=open_browser)
        self.viz.loadViewerModel()
        
        # Show initial pose
        self.display(np.zeros(self.model.nq))
    
    @property
    def url(self) -> str:
        """URL to open the visualizer in a browser."""
        return self.viz.viewer.url()
    
    def display(self, joint_angles):
        """
        Update the visualization.
        
        Args:
            joint_angles: Array of joint positions in radians
        """
        q = np.asarray(joint_angles).flatten()
        self.viz.display(q)
    
    def add_marker(self, name, position, color=[0, 1, 0], radius=0.01):
        """
        Add a sphere marker to the scene.
        
        Args:
            name: Unique name for the marker
            position: [x, y, z] position
            color: [r, g, b] color (0-1 range)
            radius: Sphere radius in meters
        """

        
        # Convert color to hex
        hex_color = int(color[0]*255) << 16 | int(color[1]*255) << 8 | int(color[2]*255)
        
        # Create sphere
        self.viz.viewer[f"markers/{name}"].set_object(
            g.Sphere(radius),
            g.MeshLambertMaterial(color=hex_color, opacity=0.8)
        )
        
        # Set position
        self.viz.viewer[f"markers/{name}"].set_transform(
            tf.translation_matrix(position)
        )
    
    def remove_marker(self, name):
        """Remove a marker by name."""
        self.viz.viewer[f"markers/{name}"].delete()
    
    def clear_markers(self):
        """Remove all markers."""
        self.viz.viewer["markers"].delete()
