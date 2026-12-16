"""Run a virtual planar board through the same calibration solver and YAML reader."""
import sys
import cv2
import numpy as np
import yaml
import pytest
from gt_vision import calibrate_checkerboard as checker
from gt_vision.mjpg_mono import make_info


def test_checkerboard(monkeypatch,tmp_path):
    board = np.zeros((54,3),np.float32)
    board[:,:2] = np.mgrid[0:9,0:6].T.reshape(-1,2)*.025
    k = np.array([[750.,0.,640.],[0.,755.,360.],[0.,0.,1.]])
    corners = []
    for i in range(15):
        r = np.array([.35*np.sin(i),.3*np.cos(i),.12*np.cos(2*i)])
        t = np.array([-.10+.12*np.cos(i),-.065+.07*np.sin(2*i),.5+.02*i])
        corners.append(cv2.projectPoints(board,r,t,k,np.zeros(5))[0])
    class Video:
        def set(self,*args): pass
        def isOpened(self): return True
        def get(self,key): return 30 if key==cv2.CAP_PROP_FPS else cv2.VideoWriter_fourcc(*"MJPG")
        def read(self): return True,np.zeros((720,1280,3),np.uint8)
        def release(self): pass
    out=tmp_path/"test.yaml"
    monkeypatch.setattr(sys,"argv",["board","--samples","15","--out",str(out)])
    monkeypatch.setattr(cv2,"VideoCapture",lambda *a:Video())
    monkeypatch.setattr(cv2,"findChessboardCorners",lambda *a:(True,corners.pop()))
    monkeypatch.setattr(cv2,"cornerSubPix",lambda gray,c,*a:c)
    monkeypatch.setattr(cv2,"waitKey",lambda *a:32)
    monkeypatch.setattr(cv2,"imshow",lambda *a:None)
    monkeypatch.setattr(cv2,"destroyAllWindows",lambda:None)
    checker.main()
    c=make_info(yaml.safe_load(out.read_text()))
    assert c.k[0]==pytest.approx(750.,abs=.1) and c.p[5]==pytest.approx(755.,abs=.1)
    assert yaml.safe_load(out.with_suffix(".quality.yaml").read_text())["views"]==15
