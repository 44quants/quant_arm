# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
import pytest
from fastapi.testclient import TestClient


@pytest.fixture(scope="module")
def client(tmp_path_factory):
    import qarm.config as c
    import qarm.server as s

    d = tmp_path_factory.mktemp("conf")
    c.CONF = d
    cfg = c.Config()
    app = s.build(s.Session(s.make_sim(False, "sim", cfg), cfg, "cubes", "simulation"), cfg)
    with TestClient(app, base_url="http://127.0.0.1:8403") as cl:
        cl.token = c.token()
        yield cl


def test_needs_the_token(client):
    assert client.get("/api/scene").status_code == 401
    assert client.post("/api/skill", json=dict(name="home")).status_code == 401
    assert client.get("/api/scene", headers={"Authorization": "Bearer wrong"}).status_code == 401


def test_rejects_foreign_host_names(client):
    """Protects against DNS rebinding: a web page must not drive the arm."""
    h = {"Authorization": f"Bearer {client.token}", "Host": "evil.example"}
    assert client.get("/api/scene", headers=h).status_code == 421


def test_skill_round_trip(client):
    h = {"Authorization": f"Bearer {client.token}"}
    assert client.post("/api/skill", json=dict(name="pick", args=dict(name="red_cube")), headers=h).json()["ok"]
    s = client.get("/api/scene", headers=h).json()
    assert s["arms"]["a1"]["holding"] == "red_cube"
    x = client.post("/api/skill", json=dict(name="__init__", args={}), headers=h).json()
    assert not x["ok"] and "unknown tool" in x["msg"]
