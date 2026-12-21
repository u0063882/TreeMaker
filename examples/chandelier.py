import argparse
from pathlib import Path
import json
from treemaker import generate_tree, mesh_tree, show_tree

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed",type=int,default=42)
    parser.add_argument("--height",type=float)
    parser.add_argument("--output",type=Path,default=Path("output"))
    parser.add_argument("--show",action="store_true")
    parser.add_argument("--color-by",default="organ_type")
    args = parser.parse_args()
    tree = generate_tree(seed=args.seed,height=args.height)
    args.output.mkdir(parents=True,exist_ok=True)
    mesh_tree(tree).save(args.output/"chandelier.vtp")
    data = {"system":tree.system,"seed":tree.seed,"version":"0.1.0","parameters":tree.parameters,
            "branches":[{**vars(b),"centerline":b.centerline.tolist(),"radii":b.radii.tolist()} for b in tree.branches]}
    (args.output/"chandelier.json").write_text(json.dumps(data,indent=2))
    print(f"Generated {len(tree.branches)} branches in {args.output}")
    if args.show:
        show_tree(tree,args.color_by)

if __name__=="__main__":
    main()
