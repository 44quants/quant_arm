# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Local face recognition: YuNet finds faces, SFace tells people apart.

Everything stays on this computer. Only people who were enrolled by name are
recognised; pictures are never stored, only a 128-number signature.
"""

from __future__ import annotations

import hashlib
import json

import cv2
import httpx
import numpy as np

from .config import CONF, DATA

BASE = "https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models"
MODELS = {
    "yunet": (f"{BASE}/face_detection_yunet/face_detection_yunet_2023mar.onnx", "8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4"),
    "sface": (f"{BASE}/face_recognition_sface/face_recognition_sface_2021dec.onnx", "0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79"),
}
SAME = 0.363  # cosine threshold recommended by the SFace authors


def model(name: str) -> str:
    url, sha = MODELS[name]
    p = DATA / "models" / url.rsplit("/", 1)[1]
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        b = httpx.get(url, follow_redirects=True, timeout=120).raise_for_status().content
        if hashlib.sha256(b).hexdigest() != sha:
            raise RuntimeError(f"{p.name}: checksum mismatch, download rejected")
        p.write_bytes(b)
    return str(p)


class Faces:
    def __init__(self, db=CONF / "faces.json"):
        self.db = db
        self.people = {k: np.array(v, np.float32) for k, v in json.loads(db.read_text()).items()} if db.exists() else {}
        self.det = cv2.FaceDetectorYN.create(model("yunet"), "", (320, 320), 0.8)
        self.rec = cv2.FaceRecognizerSF.create(model("sface"), "")

    def find(self, rgb):
        """[(box, name or None, score, signature)], largest face first."""
        img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        self.det.setInputSize((img.shape[1], img.shape[0]))
        _, rows = self.det.detect(img)
        out = []
        for r in rows if rows is not None else []:
            f = self.rec.feature(self.rec.alignCrop(img, r)).ravel().copy()
            f /= np.linalg.norm(f)
            best = max(((float((v @ f).max()), n) for n, v in self.people.items()), default=(0.0, None))
            out.append((r[:4].astype(int).tolist(), best[1] if best[0] > SAME else None, round(best[0], 3), f))
        out.sort(key=lambda t: -t[0][2] * t[0][3])
        return out

    def enroll(self, name: str, pictures) -> int:
        """Store signatures from pictures that show exactly one face."""
        sig = [f[0][3] for p in pictures if len(f := self.find(p)) == 1]
        if sig:
            old = self.people.get(name)
            self.people[name] = np.vstack([*([old] if old is not None else []), *sig])[-20:]
            self._save()
        return len(sig)

    def forget(self, name: str) -> bool:
        gone = self.people.pop(name, None) is not None
        self._save()
        return gone

    def _save(self):
        self.db.parent.mkdir(parents=True, exist_ok=True)
        self.db.write_text(json.dumps({k: v.round(5).tolist() for k, v in self.people.items()}))
        self.db.chmod(0o600)
