"""PDX Beacon Studio (IZ7PDX, GPL-3.0) - interface languages.

The texts are in lang/<code>.py (dictionary D: key -> text, {name} placeholders as in str.format).
Italian (lang/it.py) is the reference: a key missing in a language falls back to English, then Italian.
Same 12 languages as the READMEs.
"""
from __future__ import annotations

import importlib

LANGS = (("en", "English"), ("it", "Italiano"), ("de", "Deutsch"), ("fr", "Français"), ("es", "Español"),
         ("pt", "Português"), ("nl", "Nederlands"), ("pl", "Polski"), ("cs", "Čeština"), ("ru", "Русский"),
         ("ja", "日本語"), ("zh", "中文"))
CODES = tuple(c for c, _ in LANGS)

_lang = "en"
_cache: dict[str, dict[str, str]] = {}


def table(code: str) -> dict[str, str]:
    if code not in _cache:
        _cache[code] = importlib.import_module(f"lang.{code}").D
    return _cache[code]


def set_lang(code: str) -> str:
    global _lang
    _lang = code if code in CODES else "en"
    return _lang


def lang() -> str:
    return _lang


def guess(system_name: str) -> str:
    """code from the system language (e.g. 'it_IT'); English if it is not among the 12"""
    c = (system_name or "").replace("-", "_").split("_")[0].lower()
    return c if c in CODES else "en"


def T(key: str, **kw) -> str:
    for code in (_lang, "en", "it"):
        s = table(code).get(key)
        if s is not None:
            return s.format(**kw) if kw else s
    return key


def num(x: float, fmt: str) -> str:
    """number with the decimal comma in the languages that use it"""
    s = format(x, fmt)
    return s if _lang in ("en", "ja", "zh") else s.replace(".", ",")
