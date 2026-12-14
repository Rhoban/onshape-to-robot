import sys
from colorama import Fore, Back, Style, just_fix_windows_console

just_fix_windows_console()

# Plain print() calls (e.g. with part names) should not crash when the console
# encoding (e.g. cp1252 on Windows) can't display some characters
for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(errors="backslashreplace")
    except (AttributeError, ValueError):
        pass


def _console_text(text: str) -> str:
    """Escape characters the active console encoding cannot display."""
    encoding = getattr(sys.stdout, "encoding", None)
    if encoding is None:
        return text
    return text.encode(encoding, errors="backslashreplace").decode(encoding)


def error(text: str):
    return Fore.RED + _console_text(text) + Style.RESET_ALL

def bright(text: str):
    return Style.BRIGHT + _console_text(text) + Style.RESET_ALL

def info(text: str):
    return Fore.BLUE + _console_text(text) + Style.RESET_ALL

def success(text: str):
    return Fore.GREEN + _console_text(text) + Style.RESET_ALL

def warning(text: str):
    return Fore.YELLOW + _console_text(text) + Style.RESET_ALL

def dim(text: str):
    return Style.DIM + _console_text(text) + Style.RESET_ALL
