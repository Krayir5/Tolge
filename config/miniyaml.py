"""Dependency-free reader for the YAML subset used by design files.

PyYAML is used when it is installed; otherwise this parser handles:

* block mappings (``key: value``) and block sequences (``- item``), nested by
  indentation (spaces only);
* sequence items that start a mapping (``- name: fin`` followed by indented keys);
* scalars: integers, floats (``1e-3``, ``.inf`` rejected later by validation),
  ``true/false``, ``null/~``, single- or double-quoted and plain strings;
* flow sequences and mappings on one line (``[1.0, 0, 0]``, ``{shape: box, size: [1, 2, 3]}``);
* ``#`` comments and blank lines.

Anchors, tags, multi-line strings and multi-document streams are not supported
and raise ``YamlError`` with the line number.
"""
from __future__ import annotations

import re


class YamlError(ValueError):
    pass


_NUM = re.compile(r"^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$")


def loads(text: str):
    try:
        import yaml  # type: ignore
    except ImportError:
        return _Parser(text).parse()
    return yaml.safe_load(text)


def _strip_comment(line: str) -> str:
    out, quote = [], None
    for i, ch in enumerate(line):
        if quote:
            if ch == quote:
                quote = None
        elif ch in "'\"":
            quote = ch
        elif ch == "#" and (i == 0 or line[i - 1] in " \t"):
            break
        out.append(ch)
    return "".join(out).rstrip()


def scalar(tok: str, lineno: int = 0):
    t = tok.strip()
    if t == "" or t in ("null", "~", "Null", "NULL"):
        return None
    if t in ("true", "True", "TRUE"):
        return True
    if t in ("false", "False", "FALSE"):
        return False
    if t.lower() in (".nan", ".inf", "+.inf", "-.inf"):      # YAML spellings; validation rejects them
        return float(t.lower().replace(".", ""))
    if len(t) >= 2 and t[0] == t[-1] and t[0] in "'\"":
        return t[1:-1]
    if _NUM.match(t):
        return float(t) if any(c in t for c in ".eE") else int(t)
    if t[0] in "[{":
        return _Flow(t, lineno).parse()
    if t[0] in "&*!|>":
        raise YamlError(f"line {lineno}: unsupported YAML feature {t[0]!r} (use JSON or plain values)")
    return t


class _Flow:
    """One-line flow collections: [a, b], {k: v}."""

    def __init__(self, s, lineno):
        self.s, self.i, self.lineno = s, 0, lineno

    def parse(self):
        v = self._value()
        if self.s[self.i:].strip():
            self._err("unexpected text after value")
        return v

    def _err(self, msg):
        raise YamlError(f"line {self.lineno}: {msg} in {self.s!r}")

    def _ws(self):
        while self.i < len(self.s) and self.s[self.i] == " ":
            self.i += 1

    def _value(self):
        self._ws()
        if self.i >= len(self.s):
            self._err("missing value")
        c = self.s[self.i]
        if c == "[":
            return self._seq()
        if c == "{":
            return self._map()
        if c in "'\"":
            j = self.s.find(c, self.i + 1)
            if j < 0:
                self._err("unterminated string")
            v, self.i = self.s[self.i + 1:j], j + 1
            return v
        j = self.i
        while j < len(self.s) and self.s[j] not in ",]}":
            j += 1
        tok, self.i = self.s[self.i:j], j
        return scalar(tok, self.lineno)

    def _seq(self):
        self.i += 1
        out = []
        self._ws()
        if self.s[self.i:self.i + 1] == "]":
            self.i += 1
            return out
        while True:
            out.append(self._value())
            self._ws()
            c = self.s[self.i:self.i + 1]
            self.i += 1
            if c == "]":
                return out
            if c != ",":
                self._err("expected ',' or ']'")

    def _map(self):
        self.i += 1
        out = {}
        self._ws()
        if self.s[self.i:self.i + 1] == "}":
            self.i += 1
            return out
        while True:
            self._ws()
            j = self.s.find(":", self.i)
            if j < 0:
                self._err("expected 'key: value'")
            key = self.s[self.i:j].strip().strip("'\"")
            self.i = j + 1
            out[key] = self._value()
            self._ws()
            c = self.s[self.i:self.i + 1]
            self.i += 1
            if c == "}":
                return out
            if c != ",":
                self._err("expected ',' or '}'")


class _Parser:
    def __init__(self, text: str):
        self.lines = []
        for n, raw in enumerate(text.splitlines(), 1):
            if "\t" in raw[: len(raw) - len(raw.lstrip())]:
                raise YamlError(f"line {n}: tabs are not allowed for indentation")
            s = _strip_comment(raw)
            if s.strip() in ("", "---"):
                continue
            self.lines.append((len(s) - len(s.lstrip(" ")), s.strip(), n))
        self.k = 0

    def parse(self):
        if not self.lines:
            return None
        v = self._block(self.lines[0][0])
        if self.k < len(self.lines):
            _, s, n = self.lines[self.k]
            raise YamlError(f"line {n}: unexpected indentation at {s!r}")
        return v

    def _block(self, indent):
        s = self.lines[self.k][1]
        return self._seq(indent) if s == "-" or s.startswith("- ") else self._map(indent)

    def _key(self, s, n):
        m = re.match(r"^('[^']*'|\"[^\"]*\"|[^:#]+?)\s*:(\s+|$)(.*)$", s)
        if not m:
            raise YamlError(f"line {n}: expected 'key: value', got {s!r}")
        return m.group(1).strip("'\""), m.group(3)

    def _map(self, indent):
        out = {}
        while self.k < len(self.lines):
            ind, s, n = self.lines[self.k]
            if ind < indent:
                break
            if ind > indent:
                raise YamlError(f"line {n}: unexpected indentation at {s!r}")
            if s.startswith("- "):
                raise YamlError(f"line {n}: sequence item where a mapping key was expected")
            key, rest = self._key(s, n)
            if key in out:
                raise YamlError(f"line {n}: duplicate key {key!r}")
            self.k += 1
            if rest.strip():
                out[key] = scalar(rest, n)
            elif self.k < len(self.lines) and self.lines[self.k][0] > indent:
                out[key] = self._block(self.lines[self.k][0])
            elif self.k < len(self.lines) and self.lines[self.k][0] == indent and self.lines[self.k][1].startswith("- "):
                out[key] = self._seq(indent)      # "key:\n- a\n- b" at the same indent
            else:
                out[key] = None
        return out

    def _seq(self, indent):
        out = []
        while self.k < len(self.lines):
            ind, s, n = self.lines[self.k]
            if ind < indent or not (s.startswith("- ") or s == "-"):
                if ind > indent:
                    raise YamlError(f"line {n}: unexpected indentation at {s!r}")
                break
            if ind > indent:
                raise YamlError(f"line {n}: unexpected indentation at {s!r}")
            item = s[1:].strip()
            if not item:
                self.k += 1
                out.append(self._block(self.lines[self.k][0]) if self.k < len(self.lines) and self.lines[self.k][0] > indent else None)
                continue
            if re.match(r"^('[^']*'|\"[^\"]*\"|[^:#\[{'\"]+?)\s*:(\s|$)", item):
                # "- key: v" starts a mapping whose keys are indented to the item text
                sub = ind + (len(s) - len(item))
                self.lines[self.k] = (sub, item, n)
                out.append(self._map(sub))
            else:
                self.k += 1
                out.append(scalar(item, n))
        return out
