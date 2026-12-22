def label_scan(scan, face_labels):
    return {**scan,**{k:v[scan["face_id"]] for k,v in face_labels.items()}}
