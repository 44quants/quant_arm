# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""What skills return: a small dict that a language model can read."""


class SkillError(RuntimeError):
    """Expected failure with a message for the model."""


def ok(msg, **kw):
    return {"ok": True, "msg": msg, **kw}


def fail(msg, **kw):
    return {"ok": False, "msg": msg, **kw}
