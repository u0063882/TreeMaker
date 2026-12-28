"""SLAM for real and simulated Ouster recordings, built on the Ouster SDK.

recording.py   real pcap/osf recordings            simulated.py  TreeMaker scan folders
engine.py      runs the SDK SLAM, frame by frame   trajectory.py poses, export, errors
checks.py      quality checks                      mapping.py    point-cloud map

Needs the optional ouster-sdk package; adapted from the GreensprayAI moving pilot.
"""
