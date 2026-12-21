from .generator import generate_tree
from .model import Tree, Branch

def mesh_tree(*args, **kwargs):
    from .meshing import mesh_tree as impl
    return impl(*args, **kwargs)

def show_tree(*args, **kwargs):
    from .meshing import show_tree as impl
    return impl(*args, **kwargs)
