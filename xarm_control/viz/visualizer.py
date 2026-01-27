"""
Visualizer - MeshCat visualization for xArm
"""
import numpy as np
import os
from typing import List, Optional

try:
    import pinocchio as pin
    from pinocchio.visualize import MeshcatVisualizer
except ImportError:
    raise ImportError("Pinocchio required for visualization")


class Visualizer:
    """
    MeshCat-based robot visualizer
    
    Example:
        viz = Visualizer()
        viz.display([0, 0.5, -0.5, 0.3, 0])
        viz.add_marker("target", [0.15, 0, 0.1])
    """
    
    def __init__(self, urdf_path: str = None, open_browser: bool = True):
        """
        Initialize visualizer
        
        Args:
            urdf_path: Path to URDF file
            open_browser: Open browser automatically
        """
        if urdf_path is None:
            urdf_path = os.path.join(
                os.path.dirname(__file__), '..', '..', 'urdf', 'xarm.urdf'
            )
        
        urdf_dir = os.path.dirname(urdf_path)
        
        # Load model
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.collision_model = pin.buildGeomFromUrdf(
            self.model, urdf_path, pin.GeometryType.COLLISION,
            package_dirs=[urdf_dir]
        )
        self.visual_model = pin.buildGeomFromUrdf(
            self.model, urdf_path, pin.GeometryType.VISUAL,
            package_dirs=[urdf_dir]
        )
        self.data = self.model.createData()
        
        # Create visualizer
        self.viz = MeshcatVisualizer(
            self.model, self.collision_model, self.visual_model
        )
        self.viz.initViewer(open=open_browser)
        self.viz.loadViewerModel()
        
        # Initial display
        self.q = np.zeros(self.model.nq)
        self.viz.display(self.q)
    
    @property
    def url(self) -> str:
        """Get MeshCat viewer URL"""
        return self.viz.viewer.url()
    
    def display(self, q: np.ndarray) -> None:
        """
        Display robot at configuration
        
        Args:
            q: Joint positions
        """
        self.q = np.asarray(q).flatten()
        self.viz.display(self.q)
    
    def add_marker(self, name: str, position: List[float],
                   color: List[float] = [0, 1, 0],
                   radius: float = 0.01) -> None:
        """
        Add sphere marker
        
        Args:
            name: Marker name
            position: [x, y, z]
            color: [r, g, b] (0-1)
            radius: Sphere radius
        """
        import meshcat.geometry as g
        import meshcat.transformations as tf
        
        rgba = int(color[0]*255) << 16 | int(color[1]*255) << 8 | int(color[2]*255)
        self.viz.viewer[f"markers/{name}"].set_object(
            g.Sphere(radius),
            g.MeshLambertMaterial(color=rgba, opacity=0.8)
        )
        self.viz.viewer[f"markers/{name}"].set_transform(
            tf.translation_matrix(position)
        )
    
    def remove_marker(self, name: str) -> None:
        """Remove marker by name"""
        self.viz.viewer[f"markers/{name}"].delete()
    
    def clear_markers(self) -> None:
        """Remove all markers"""
        self.viz.viewer["markers"].delete()
