"""Compose independent tree meshes in SI world coordinates."""
import numpy as np
import trimesh
from growth import generate, mesh_branches

def build_orchard(cfg, rows=2, trees_per_row=3, row_spacing=3.5,
                  tree_spacing=1.5, seed=42, ground=True):
    if rows<1 or trees_per_row<1 or min(row_spacing,tree_spacing)<=0:
        raise ValueError("Invalid orchard layout")
    meshes=[]; tree_ids=[]; branch_ids=[]; roles=[]; instances=[]
    seeds=np.random.SeedSequence(seed).spawn(rows*trees_per_row)
    for row in range(rows):
        for col in range(trees_per_row):
            tid=row*trees_per_row+col
            origin=np.array([(col-(trees_per_row-1)/2)*tree_spacing,
                             (row-(rows-1)/2)*row_spacing,0.])
            child_seed=int(seeds[tid].generate_state(1)[0])
            branches=generate(cfg,child_seed)
            mesh,labels=mesh_branches(branches)
            mesh.apply_translation(origin)
            meshes.append(mesh)
            tree_ids.extend([tid]*len(labels)); branch_ids.extend(labels)
            roles.extend([branches[i]["role"] for i in labels])
            instances.append(dict(tree_id=tid,row=row,column=col,seed=child_seed,
                                  origin=origin.tolist(),branch_count=len(branches)))
    if ground:
        size_x=(trees_per_row-1)*tree_spacing+6
        size_y=(rows-1)*row_spacing+6
        m=trimesh.creation.box(extents=[size_x,size_y,.05])
        m.apply_translation([0,0,-.025]); meshes.append(m)
        tree_ids.extend([-1]*len(m.faces)); branch_ids.extend([-1]*len(m.faces))
        roles.extend(["ground"]*len(m.faces))
    mesh=trimesh.util.concatenate(meshes)
    return mesh,dict(tree_id=np.asarray(tree_ids,dtype=np.int64),
                     branch_id=np.asarray(branch_ids,dtype=np.int64),
                     organ_type=np.asarray(roles)),instances

def label_scan(scan, face_labels):
    return {**scan,**{k:v[scan["face_id"]] for k,v in face_labels.items()}}
