import sys

from onshape_to_robot.message import success


def test_message_escapes_characters_unavailable_in_console_encoding(monkeypatch):
    class Console:
        encoding = "cp1252"

    monkeypatch.setattr(sys, "stdout", Console())

    message = success("part 客")

    assert r"\u5ba2" in message
    message.encode("cp1252")


def test_plain_print_does_not_crash_with_limited_console_encoding():
    """Importing message makes plain print() escape unsupported characters"""
    import os
    import subprocess

    code = "import onshape_to_robot.message; print('part \u5ba2')"
    env = dict(os.environ, PYTHONIOENCODING="cp1252")
    result = subprocess.run(
        [sys.executable, "-c", code], env=env, capture_output=True
    )

    assert result.returncode == 0, result.stderr
    assert b"\\u5ba2" in result.stdout
