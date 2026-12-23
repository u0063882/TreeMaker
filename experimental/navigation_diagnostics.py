"""Plot measured navigation observations and errors against simulation truth."""
import argparse
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    args=parser.parse_args()
    with np.load(args.folder/"imu.npz",allow_pickle=False) as d:
        fig,axes=plt.subplots(2,2,sharex=True,figsize=(11,7))
        for row,key,unit in [(0,"accel","m/s²"),(1,"gyro","rad/s")]:
            for j,name in enumerate("XYZ"):
                line,=axes[row,0].plot(d["timestamp"],d[key][:,j],label=name)
                axes[row,0].plot(d["timestamp"],d["true_"+key][:,j],"--",color=line.get_color())
                axes[row,1].plot(d["timestamp"],d[key][:,j]-d["true_"+key][:,j],label=name)
            axes[row,0].set_ylabel(unit)
            axes[row,0].set_title(key+" (solid measured, dashed truth)")
            axes[row,1].set_title(key+" error")
        for ax in axes.flat:
            ax.grid(True); ax.legend()
        for ax in axes[-1]: ax.set_xlabel("Time (s)")
        fig.tight_layout()
    if (args.folder/"gnss.npz").exists():
        with np.load(args.folder/"gnss.npz",allow_pickle=False) as d:
            dual="heading_deg" in d
            fig,axes=plt.subplots(3 if dual else 2,1,figsize=(10,8),sharex=True)
            t=d["timestamp"]
            for j in range(d["position"].shape[1]):
                error=d["position"][:,j]-d["true_position"][:,j]
                for k,name in enumerate("XYZ"):
                    axes[0].plot(t,error[:,k],label=f"GPS {j+1} {name}")
                axes[1].plot(t,np.linalg.norm(error,axis=1),label=f"GPS {j+1}")
            axes[0].set_ylabel("Position error (m)")
            axes[1].set_ylabel("3D error (m)")
            if dual:
                vehicle_path=args.folder/"vehicle_trajectory.npz"
                with np.load(vehicle_path if vehicle_path.exists() else args.folder/"trajectory.npz",allow_pickle=False) as tr:
                    from scipy.spatial.transform import Slerp
                    ts=tr["timestamp"]
                    if len(ts)>1:
                        r=Slerp(ts,Rotation.from_quat(tr["quaternion_xyzw"]))(np.clip(t,ts[0],ts[-1]))
                    else:
                        r=Rotation.from_quat(np.repeat(tr["quaternion_xyzw"],len(t),axis=0))
                    forward=r.apply([1,0,0])
                    truth=np.degrees(np.arctan2(forward[:,0],forward[:,1]))%360
                error=(d["heading_deg"]-truth+180)%360-180
                axes[2].plot(t,error,label="Heading error (vehicle +X)" if vehicle_path.exists() else "Heading error (OS0 +X)")
                axes[2].set_ylabel("Degrees")
                twin=axes[2].twinx()
                twin.plot(t,np.linalg.norm(d["measured_baseline"],axis=1)-np.linalg.norm(d["true_baseline"],axis=1),"--",label="Baseline error")
                twin.set_ylabel("Baseline error (m)")
                twin.legend(loc="upper right")
            for ax in axes: ax.grid(True); ax.legend(loc="upper left")
            axes[-1].set_xlabel("Time (s)")
            fig.tight_layout()
    plt.show()


if __name__=="__main__":
    main()
