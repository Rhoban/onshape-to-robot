import sys

from onshape_to_robot.message import success


def test_message_escapes_characters_unavailable_in_console_encoding(monkeypatch):
    class Console:
        encoding = "cp1252"

    monkeypatch.setattr(sys, "stdout", Console())

    message = success("part 客")

    assert r"\u5ba2" in message
    message.encode("cp1252")
