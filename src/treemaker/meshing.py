import numpy as np
import pyvista as pv

ROLES = ("trunk","leader","scaffold","lateral","spur","shoot")
WOOD = ("mature","one_year","unknown")

def mesh_tree(tree, n_sides=12):
    parts = []
    for b in tree.branches:
        line = pv.lines_from_points(b.centerline)
        line.point_data["radius"] = b.radii
        mesh = line.tube(scalars="radius",absolute=True,n_sides=n_sides,capping=True).triangulate()
        for key,value in {"branch_id":b.id,"parent_id":-1 if b.parent_id is None else b.parent_id,
                          "organ_type":ROLES.index(b.role),"wood_class":WOOD.index(b.wood_class),
                          "branch_order":b.order,"tree_id":0}.items():
            mesh.cell_data[key] = np.full(mesh.n_cells,value,dtype=np.int32)
        tangent = b.centerline[-1]-b.centerline[-2]
        tangent /= np.linalg.norm(tangent)
        faces = mesh.faces.reshape(-1,4)[:,1:]
        projection = (mesh.points[faces]-b.centerline[-1])@tangent
        mesh.cell_data["is_pruning_cut"] = ((np.abs(projection).max(axis=1)<1e-6)&(b.end_type=="pruned")).astype(np.uint8)
        parts.append(mesh)
    return pv.merge(parts,merge_points=False)

def show_tree(tree,color_by="organ_type"):
    mesh = mesh_tree(tree)
    plotter = pv.Plotter()
    if color_by in ("organ_type","wood_class"):
        names = ROLES if color_by=="organ_type" else WOOD
        colors = ["#795638","#a58058","#c58e50","#5289a8","#71974c","#a3c96c"] if color_by=="organ_type" else ["#896547","#9bbd65","#aaaaaa"]
        plotter.add_mesh(mesh,scalars=color_by,cmap=colors,clim=(-.5,len(names)-.5),
                         n_colors=len(names),annotations=dict(enumerate(names)),show_scalar_bar=True)
    else:
        plotter.add_mesh(mesh,scalars=color_by)
    plotter.add_axes()
    plotter.view_xz()
    plotter.show()
