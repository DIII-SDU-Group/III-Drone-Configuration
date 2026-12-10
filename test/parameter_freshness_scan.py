#!/usr/bin/env python3
"""Static scan for stored reads of runtime-editable III-Drone parameters.

The rule (docs/configuration-system.md, "Parameter freshness"): a node reads a
parameter that the schema does not declare ``constant: true`` through the
Configurator, or a derived view of it, each time it uses the value. Reading it
once and keeping the value in a member, a static or global, a captured copy or
a long-lived object built at configure time means an operator change never
takes effect.

The scanner is heuristic. It finds Configurator reads in C++ (a small
statement/scope parser over comment- and string-masked source) and Python
(``ast``), resolves the parameter name, follows the value through local
variables, helper wrappers and functions that return it, and reports every
place the value is stored:

* ``member``: assigned to a member (``foo_ = ...``, ``this->foo``, ``self.foo``),
  or to a field of one, or appended/inserted into one;
* ``static`` / ``global``: a function-local ``static``, a namespace-scope or
  module-scope variable, a class attribute;
* ``sink:<call>``: passed into a long-lived object (timer, publisher,
  subscription, thread, ``make_shared``/``make_unique``/``new``), including a
  copy captured by a lambda handed to it;
* ``initializer:<member>``: a constructor member-initializer.

A store of a ``constant: true`` parameter is allowed. An explicit marker on or
just above the store allows a runtime-editable one::

    // iii-parameter-cache: /a/b rebuilt on change by OnParameterChange
    #  iii-parameter-cache: /a/b rebuilt on change by on_parameter_change

when ``OnParameterChange`` is defined in the same package, mentions ``/a/b``
in its body and is referenced elsewhere (registered).

A per-event snapshot (a plan computed from the values current when an event
begins and kept, unchanged, until that event ends; the next event reads them
again) is allowed by a marker on the store's line or in the comment lines
directly above it::

    // iii-parameter-snapshot: /a/b <reason>
    #  iii-parameter-snapshot: /a/* <reason>

when the name (a glob is allowed) matches a schema parameter and the reason is
not empty.

Run it from a workspace checkout to print the report:

    python3 src/III-Drone-Configuration/test/parameter_freshness_scan.py [--workspace DIR] [--json]
"""

from __future__ import annotations

import argparse
import ast
import bisect
import fnmatch
import json
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

import yaml


###############################################################################
# Configuration of the scan
###############################################################################

# The III packages, and the public charger/gripper driver whose plain ROS
# parameters (absolute names under /payload/charger_gripper/) the
# configuration server manages like any managed node's.
PACKAGE_GLOBS = ("src/III-Drone-*", "tools/III-Drone-*", "src/magnetic-charger-gripper-ros2")

SKIPPED_DIRECTORY_NAMES = {
    ".git", "build", "install", "log", "node_modules", "__pycache__",
    "test", "tests", "testing", "Gazebo-simulation-assets", "patches",
    "docs", "launch", "config", "resources",
}

CPP_SUFFIXES = {".cpp", ".cc", ".cxx", ".hpp", ".hh", ".h"}
PY_SUFFIXES = {".py"}

# The Configurator implementation itself is not a client of it.
IMPLEMENTATION_FILES = {
    "III-Drone-Configuration/src/",
    "III-Drone-Configuration/include/",
    "III-Drone-Configuration/iii_drone_configuration/configurator.py",
    "III-Drone-Configuration/iii_drone_configuration/configuration.py",
}

READ_METHODS_CPP = ("GetParameter", "get_parameter")
READ_METHODS_PY = ("get_parameter",)

# Calls whose result outlives the statement: a value passed in is kept.
SINK_CALLS = {
    "create_wall_timer", "create_timer", "create_publisher", "create_subscription",
    "create_service", "create_client", "create_generic_subscription",
    "create_generic_publisher", "create_server", "make_shared", "make_unique",
    "allocate_shared", "thread", "jthread", "async", "Thread", "Timer",
    "ActionServer", "ActionClient",
}
# Methods that keep their argument when called on a member.
STORING_METHOD_RE = re.compile(
    r"^(?:emplace\w*|push_\w+|insert|assign|reset|resize|append|extend|add|update|setdefault"
    r"|[sS]et[A-Z_]\w*|set|[cC]onfigure\w*|[iI]nit\w*|[rR]egister\w*|[aA]dd[A-Z_]\w*)$"
)

MARKER_RE = re.compile(
    r"iii-parameter-cache:\s*(?P<parameter>\S+)\s+rebuilt\s+on\s+change\s+by\s+(?P<callback>[\w:.]+)"
)
SNAPSHOT_MARKER_RE = re.compile(
    r"iii-parameter-snapshot:[ \t]*(?P<parameter>(?!\*/)\S+)?(?:[ \t]+(?P<reason>.*?))?[ \t]*(?:\*/[ \t]*)?$"
)

CPP_KEYWORDS = {
    "if", "for", "while", "switch", "return", "sizeof", "decltype", "catch",
    "static_assert", "alignof", "noexcept", "new", "delete", "throw", "case",
    "else", "do", "try", "goto", "co_return", "typeid", "typedef", "using",
    "template", "operator", "defined",
}
CPP_DECL_QUALIFIERS = (
    "static", "const", "constexpr", "inline", "thread_local", "volatile", "mutable",
    "extern", "unsigned", "signed", "long", "short", "typename", "struct", "class",
)
# Calls through which a parameter value passes unchanged (the result is still
# the value): casts, durations, clamps, aggregates.
CPP_TRANSPARENT_CALLS = {
    "static_cast", "reinterpret_cast", "const_cast", "double", "float", "int", "long",
    "bool", "size_t", "int64_t", "uint64_t", "int32_t", "uint32_t", "uint16_t", "uint8_t",
    "milliseconds", "seconds", "microseconds", "nanoseconds", "minutes", "duration",
    "duration_cast", "Duration", "from_seconds", "from_nanoseconds", "min", "max", "clamp",
    "abs", "fabs", "round", "lround", "llround", "ceil", "floor", "string", "move",
    "optional", "make_optional", "make_pair", "make_tuple", "pair", "tuple", "vector_t",
    "Vector3d", "Vector2d", "Vector4d", "VectorXd", "Matrix3d", "Quaterniond", "quat_t",
    "vector", "array", "deg2rad", "rad2deg",
}
CPP_PURE_TOKENS = {
    "std", "rclcpp", "Eigen", "chrono", "true", "false", "nullptr", "const", "auto",
    "sizeof", "M_PI", "INFINITY", "NAN", "numeric_limits", "infinity", "quiet_NaN",
}
PSEUDO = "\x01"  # prefix of a function-argument pseudo parameter
VALUE_ACCESSORS = {
    "count", "value", "get", "seconds", "nanoseconds", "c_str", "str", "as_double",
    "as_int", "as_bool", "as_string", "to_chrono", "load", "Load",
}
CONFIG_TYPE_RE = re.compile(r"(?:Config|Configuration|Parameters|Params|Limits|Options|Settings|Constraints)$")
COMMON_FUNCTION_NAMES = {
    "get", "Get", "value", "Load", "load", "data", "size", "name", "at", "find",
    "now", "count", "begin", "end", "front", "back", "str", "c_str", "as_double",
    "as_int", "as_bool", "as_string", "GetState", "state", "main", "lock",
}


###############################################################################
# Data
###############################################################################


@dataclass(frozen=True)
class SchemaParameter:
    name: str
    constant: bool
    type: str = ""


@dataclass
class Violation:
    package: str
    path: str  # relative to the workspace
    line: int
    parameter: str
    kind: str
    target: str
    read_line: int
    detail: str = ""
    marker: Optional[str] = None

    @property
    def key(self) -> str:
        return f"{self.path}::{self.target}::{self.parameter}"

    def as_dict(self) -> dict:
        return {
            "package": self.package,
            "path": self.path,
            "line": self.line,
            "parameter": self.parameter,
            "kind": self.kind,
            "target": self.target,
            "read_line": self.read_line,
            "detail": self.detail,
            "key": self.key,
        }


@dataclass
class MarkerProblem:
    path: str
    line: int
    message: str


@dataclass
class ScanResult:
    violations: List[Violation] = field(default_factory=list)
    allowed_constant: List[Violation] = field(default_factory=list)
    allowed_marker: List[Violation] = field(default_factory=list)
    allowed_snapshot: List[Violation] = field(default_factory=list)
    unresolved: List[Violation] = field(default_factory=list)
    marker_problems: List[MarkerProblem] = field(default_factory=list)
    files_scanned: int = 0
    reads_found: int = 0


###############################################################################
# Schema
###############################################################################


def load_schema(schema_file: Path) -> Dict[str, SchemaParameter]:
    data = yaml.safe_load(schema_file.read_text(encoding="utf-8")) or {}
    parameters: Dict[str, SchemaParameter] = {}

    def walk(node, prefix):
        if isinstance(node, dict) and "type" in node and "value" in node and not isinstance(node["type"], dict):
            parameters[prefix] = SchemaParameter(prefix, bool(node.get("constant", False)), str(node["type"]))
            return
        if isinstance(node, dict):
            for key, value in node.items():
                walk(value, f"{prefix}/{key}")

    walk(data, "")
    return parameters


class NameMatcher:
    """Matches a (possibly partial) parameter name against the schema."""

    def __init__(self, schema: Dict[str, SchemaParameter]):
        self.schema = schema

    def match(self, name: Optional[str]) -> List[SchemaParameter]:
        if name is None:
            return []
        if "*" not in name:
            entry = self.schema.get(name)
            return [entry] if entry else []
        regex = re.compile("^" + ".*".join(re.escape(part) for part in name.split("*")) + "$")
        return [entry for key, entry in self.schema.items() if regex.match(key)]


###############################################################################
# Shared helpers
###############################################################################


def _line_of(text: str, offset: int) -> int:
    return text.count("\n", 0, offset) + 1


def _wildcard_join(parts: Sequence[Optional[str]]) -> Optional[str]:
    if not parts:
        return None
    out = "".join(part if part is not None else "*" for part in parts)
    out = re.sub(r"\*+", "*", out)
    if out.replace("*", "") == "":
        return None
    return out


###############################################################################
# C++ lexing
###############################################################################


@dataclass
class CppSource:
    path: Path
    rel: str
    text: str
    code: str  # comments blanked
    masked: str  # comments and string/char literal contents blanked
    literals: Dict[int, Tuple[int, str]]  # start offset of opening quote -> (end offset after closing quote, value)


def lex_cpp(path: Path, rel: str, text: str) -> CppSource:
    code = list(text)
    masked = list(text)
    literals: Dict[int, Tuple[int, str]] = {}
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if c == "/" and i + 1 < n and text[i + 1] == "/":
            j = text.find("\n", i)
            j = n if j < 0 else j
            for k in range(i, j):
                code[k] = " "
                masked[k] = " "
            i = j
            continue
        if c == "/" and i + 1 < n and text[i + 1] == "*":
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            for k in range(i, j):
                if text[k] != "\n":
                    code[k] = " "
                    masked[k] = " "
            i = j
            continue
        if c == "R" and text.startswith('R"', i) and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_")):
            m = re.match(r'R"([^(\s]*)\(', text[i:])
            if m:
                delim = ")" + m.group(1) + '"'
                body_start = i + m.end()
                j = text.find(delim, body_start)
                j = n if j < 0 else j + len(delim)
                value = text[body_start:max(body_start, j - len(delim))]
                literals[i + 1] = (j, value)
                for k in range(i + 2, j - 1):
                    if text[k] != "\n":
                        masked[k] = "x"
                i = j
                continue
        if c == '"' or (c == "'" and not (i > 0 and (text[i - 1].isalnum()))):
            quote = c
            j = i + 1
            value_chars = []
            while j < n and text[j] != quote:
                if text[j] == "\\" and j + 1 < n:
                    value_chars.append(text[j:j + 2])
                    j += 2
                    continue
                if text[j] == "\n":
                    break
                value_chars.append(text[j])
                j += 1
            end = min(n, j + 1)
            if quote == '"':
                literals[i] = (end, "".join(value_chars))
            for k in range(i + 1, end - 1):
                masked[k] = "x"
            i = end
            continue
        i += 1
    return CppSource(path, rel, text, "".join(code), "".join(masked), literals)


def _match_forward(masked: str, start: int, open_char: str, close_char: str) -> int:
    depth = 0
    for index in range(start, len(masked)):
        ch = masked[index]
        if ch == open_char:
            depth += 1
        elif ch == close_char:
            depth -= 1
            if depth == 0:
                return index
    return len(masked) - 1


def _match_backward(masked: str, end: int, open_char: str, close_char: str) -> int:
    depth = 0
    for index in range(end, -1, -1):
        ch = masked[index]
        if ch == close_char:
            depth += 1
        elif ch == open_char:
            depth -= 1
            if depth == 0:
                return index
    return 0


def _skip_ws_back(masked: str, index: int) -> int:
    while index >= 0 and masked[index].isspace():
        index -= 1
    return index


def _is_lambda_brace(masked: str, brace: int) -> Optional[Tuple[int, int]]:
    """Return (capture_start, params_end) if the brace opens a lambda body."""
    i = _skip_ws_back(masked, brace - 1)
    # Trailing return type / specifiers.
    m = re.search(r"(?:->\s*[\w:<>,\s\*&]+?|mutable|noexcept|constexpr|\s)*$", masked[max(0, i - 120):i + 1])
    if m and m.group(0).strip():
        i = _skip_ws_back(masked, i - len(m.group(0)))
    if i < 0:
        return None
    if masked[i] == ")":
        open_paren = _match_backward(masked, i, "(", ")")
        j = _skip_ws_back(masked, open_paren - 1)
        if j >= 0 and masked[j] == "]":
            capture = _match_backward(masked, j, "[", "]")
            # Not an array subscript: preceded by an operator or delimiter.
            k = _skip_ws_back(masked, capture - 1)
            if k < 0 or masked[k] in "(,={;:?&|!+-*/<>[" or masked[k:k + 1] == "}" or masked[max(0, k - 5):k + 1].endswith("return"):
                return capture, i
        return None
    if masked[i] == "]":
        capture = _match_backward(masked, i, "[", "]")
        k = _skip_ws_back(masked, capture - 1)
        if k < 0 or masked[k] in "(,={;:?&|!" or masked[max(0, k - 5):k + 1].endswith("return"):
            return capture, i
    return None


_CODE_HEADER_END_RE = re.compile(
    r"(?:\)|\}|:|\b(?:const|override|final|noexcept|mutable|else|do|try)|->\s*[\w:<>,\s\*&]+)$"
)


def _classify_brace(header: str) -> str:
    h = header.strip()
    h = re.sub(r"^(?:(?:public|private|protected|default)\s*:(?!:)\s*|case\s+[^:]+:(?!:)\s*)+", "", h)
    h = re.sub(r"^template\s*<.*?>\s*", "", h, flags=re.S)
    if re.match(r"^(?:inline\s+)?namespace\b", h) or re.match(r'^extern\s+"', h):
        return "namespace"
    if h.endswith("="):
        return "init"
    if re.match(r"^(?:typedef\s+)?(?:class|struct|union|enum)\b", h) and "(" not in h:
        return "class"
    if h == "" or _CODE_HEADER_END_RE.search(h):
        return "code"
    return "init"


@dataclass
class Callable:
    name: Optional[str]
    params: List[str]
    body: Tuple[int, int]
    parent: Optional["Callable"]
    is_lambda: bool
    header_span: Tuple[int, int] = (0, 0)
    locals: Set[str] = field(default_factory=set)
    taint: Dict[str, Set[str]] = field(default_factory=dict)  # local -> parameter names
    taint_lines: Dict[str, int] = field(default_factory=dict)

    def is_local(self, name: str) -> bool:
        ctx: Optional[Callable] = self
        while ctx is not None:
            if name in ctx.locals or name in ctx.params:
                return True
            ctx = ctx.parent
        return False

    def tainted(self, name: str) -> Optional[Set[str]]:
        ctx: Optional[Callable] = self
        while ctx is not None:
            if name in ctx.taint:
                return ctx.taint[name]
            if name in ctx.locals or name in ctx.params:
                return None
            ctx = ctx.parent
        return None


@dataclass
class Statement:
    start: int
    end: int
    scope: str  # file | namespace | class | code
    callable: Optional[Callable]
    is_header: bool
    lambdas: List[Tuple[int, int, int]]  # (capture_start, body_open, body_close)


def _parse_params(param_text: str) -> List[str]:
    names = []
    depth = 0
    current = []
    for ch in param_text:
        if ch in "<([{":
            depth += 1
        elif ch in ">)]}":
            depth -= 1
        if ch == "," and depth == 0:
            names.append("".join(current))
            current = []
        else:
            current.append(ch)
    if "".join(current).strip():
        names.append("".join(current))
    out = []
    for item in names:
        item = item.split("=")[0].strip()
        m = re.search(r"([A-Za-z_]\w*)\s*(?:\[[^\]]*\])?$", item)
        if m and len(item.split()) > 1 or (m and ("&" in item or "*" in item)):
            out.append(m.group(1))
    return out


def _function_from_header(masked: str, start: int, end: int) -> Tuple[Optional[str], List[str]]:
    header = masked[start:end]
    # First top-level '(' preceded by an identifier that is not a keyword.
    depth = 0
    for index, ch in enumerate(header):
        if ch == "<":
            pass
        if ch == "(" and depth == 0:
            m = re.search(r"((?:operator\s*\S+?)|[A-Za-z_~]\w*)\s*$", header[:index])
            if m and m.group(1) not in CPP_KEYWORDS:
                close = _match_forward(header, index, "(", ")")
                return m.group(1), _parse_params(header[index + 1:close])
            depth += 1
        elif ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
    return None, []


class CppParser:
    def __init__(self, src: CppSource):
        self.src = src
        self.m = src.masked
        self.statements: List[Statement] = []
        self.callables: List[Callable] = []

    def parse(self) -> None:
        self._parse_block(0, len(self.m), "file", None)

    def _parse_block(self, i: int, end: int, scope: str, callable_: Optional[Callable]) -> int:
        m = self.m
        while i < end:
            while i < end and m[i].isspace():
                i += 1
            if i >= end:
                return i
            if m[i] == "}":
                return i
            if m[i] == "#":
                # Preprocessor line (with continuations).
                while i < end:
                    j = m.find("\n", i)
                    if j < 0:
                        return end
                    if m[j - 1] == "\\":
                        i = j + 1
                        continue
                    i = j + 1
                    break
                continue
            if m[i] == ";":
                i += 1
                continue
            i = self._parse_statement(i, end, scope, callable_)
        return i

    def _parse_statement(self, s0: int, end: int, scope: str, callable_: Optional[Callable]) -> int:
        m = self.m
        i = s0
        depth = 0
        lambdas: List[Tuple[int, int, int]] = []
        while i < end:
            c = m[i]
            if c in "([":
                depth += 1
            elif c in ")]":
                depth -= 1
            elif c == "{":
                lam = _is_lambda_brace(m, i)
                if lam is not None:
                    close = _match_forward(m, i, "{", "}")
                    lambdas.append((lam[0], i, close))
                    i = close + 1
                    continue
                kind = "init" if depth > 0 else _classify_brace(m[s0:i])
                if kind == "init":
                    depth += 1
                    i += 1
                    continue
                stmt = Statement(s0, i, scope, callable_, True, lambdas)
                self.statements.append(stmt)
                child_callable = callable_
                child_scope = kind
                if kind == "code":
                    if scope in ("file", "namespace", "class") or callable_ is None:
                        name, params = _function_from_header(m, s0, i)
                        close = _match_forward(m, i, "{", "}")
                        child_callable = Callable(name, params, (i, close), None, False, (s0, i))
                        self.callables.append(child_callable)
                    else:
                        header = m[s0:i]
                        # Loop variables of range-for and catch parameters are locals.
                        for mm in re.finditer(r"(?:for|catch)\s*\(([^:;]*?)([A-Za-z_]\w*)\s*(?:\[[^\]]*\])?\s*[:)]", header):
                            child_callable.locals.add(mm.group(2))
                        for mm in re.finditer(r"\[\s*([\w\s,]+)\]\s*:", header):
                            for nm in mm.group(1).split(","):
                                child_callable.locals.add(nm.strip())
                    child_scope = "code"
                self._parse_lambdas(lambdas, child_callable if kind == "code" else callable_, s0, i)
                j = self._parse_block(i + 1, end, child_scope, child_callable)
                return j + 1
            elif c == "}":
                if depth > 0:
                    depth -= 1
                else:
                    self.statements.append(Statement(s0, i, scope, callable_, False, lambdas))
                    self._parse_lambdas(lambdas, callable_, s0, i)
                    return i
            elif c == ";" and depth == 0:
                self.statements.append(Statement(s0, i + 1, scope, callable_, False, lambdas))
                self._parse_lambdas(lambdas, callable_, s0, i)
                return i + 1
            i += 1
        self.statements.append(Statement(s0, end, scope, callable_, False, lambdas))
        self._parse_lambdas(lambdas, callable_, s0, end)
        return end

    def _parse_lambdas(self, lambdas, parent: Optional[Callable], s0: int, s1: int) -> None:
        m = self.m
        for capture, body_open, body_close in lambdas:
            params: List[str] = []
            between = m[capture:body_open]
            pm = re.search(r"\]\s*\(", between)
            if pm:
                open_paren = capture + pm.end() - 1
                close_paren = _match_forward(m, open_paren, "(", ")")
                params = _parse_params(m[open_paren + 1:close_paren])
            name = None
            prefix = m[s0:capture]
            nm = re.search(r"([A-Za-z_]\w*)\s*=\s*$", prefix)
            if nm:
                name = nm.group(1)
            lam = Callable(name, params, (body_open, body_close), parent, True, (capture, body_open))
            self.callables.append(lam)
            self._parse_block(body_open + 1, body_close, "code", lam)


###############################################################################
# C++ analysis
###############################################################################


@dataclass
class CppWrapper:
    """A helper whose parameter becomes (part of) a Configurator read name."""

    name: str
    arg_index: int
    template: List[Optional[str]]  # parts; "\0" marks the parameter slot


@dataclass
class NameBuilder:
    name: str
    params: List[str]
    expression: str


@dataclass
class DerivedFunction:
    """A function (or named lambda) whose return value carries parameter values."""

    name: str
    parameters: Set[str]


class CppPackageAnalyzer:
    def __init__(self, package: str, sources: List[CppSource], matcher: NameMatcher):
        self.package = package
        self.sources = sources
        self.matcher = matcher
        self.parsers: Dict[str, CppParser] = {}
        self.constants: Dict[str, Optional[str]] = {}
        self.wrappers: Dict[str, CppWrapper] = {}
        self.name_builders: Dict[str, NameBuilder] = {}
        self.derived: Dict[str, Set[str]] = {}
        self.types: Set[str] = set()
        self.state_members: Set[str] = set()
        self.param_summaries: Dict[str, Set[int]] = {}
        self._read_cache: Dict[str, list] = {}
        self._read_positions: Dict[str, List[int]] = {}
        self._derived_cache: Dict[tuple, list] = {}
        self._callable_cache: Dict[Tuple[str, int], Optional[Callable]] = {}
        self.violations: List[Violation] = []
        self.reads_found = 0

    # -- Preparation ---------------------------------------------------------

    def prepare(self) -> None:
        for src in self.sources:
            parser = CppParser(src)
            parser.parse()
            self.parsers[src.rel] = parser
            self._collect_constants(src)
            for mm in re.finditer(r"\b(?:class|struct|union)\s+(?:\[\[[^\]]*\]\]\s*)?([A-Za-z_]\w*)", src.masked):
                self.types.add(mm.group(1))
            for mm in re.finditer(r"\busing\s+([A-Za-z_]\w*)\s*=", src.masked):
                self.types.add(mm.group(1))
            for mm in re.finditer(
                r"(?:(?:\+\+|--)\s*(?:this\s*->\s*)?([A-Za-z_]\w*_)\b)"
                r"|(?:(?<![\w.>])(?:this\s*->\s*)?([A-Za-z_]\w*_)\s*(?:\[[^\]]*\])?\s*(?:\+\+|--|[-+*/]=))",
                src.masked,
            ):
                self.state_members.add(mm.group(1) or mm.group(2))
        for src in self.sources:
            self._collect_name_builders(src, self.parsers[src.rel])
        for src in self.sources:
            self._collect_wrappers(src, self.parsers[src.rel])

    def _collect_constants(self, src: CppSource) -> None:
        pattern = re.compile(
            r"(?:constexpr|const)\s+(?:static\s+)?(?:char\s*(?:const\s*)?\*\s*(?:const\s*)?|char\s+|"
            r"std::string_view\s+|std::string\s+|auto\s+|const\s+char\s*\*\s*(?:const\s*)?)"
            r"([A-Za-z_]\w*)\s*(?:\[\s*\])?\s*(?:=|\{)\s*\"",
        )
        for mm in pattern.finditer(src.masked):
            quote = mm.end() - 1
            literal = src.literals.get(quote)
            if literal is None:
                continue
            name = mm.group(1)
            value = literal[1]
            # Adjacent literal concatenation.
            j = literal[0]
            while True:
                k = j
                while k < len(src.masked) and src.masked[k].isspace():
                    k += 1
                if k < len(src.masked) and k in src.literals:
                    value += src.literals[k][1]
                    j = src.literals[k][0]
                    continue
                break
            if name in self.constants and self.constants[name] != value:
                self.constants[name] = None  # ambiguous
            else:
                self.constants[name] = value

    def _collect_name_builders(self, src: CppSource, parser: CppParser) -> None:
        for fn in parser.callables:
            if fn.is_lambda or not fn.name:
                continue
            header = src.masked[fn.header_span[0]:fn.header_span[1]]
            if not re.search(r"\bstd::string\b", header.split(fn.name)[0] if fn.name in header else ""):
                continue
            body = src.masked[fn.body[0] + 1:fn.body[1]]
            returns = re.findall(r"\breturn\b", body)
            if len(returns) != 1:
                continue
            rm = re.search(r"\breturn\b(.*?);", body, flags=re.S)
            if not rm:
                continue
            start = fn.body[0] + 1 + rm.start(1)
            stop = fn.body[0] + 1 + rm.end(1)
            if '"' not in src.masked[start:stop]:
                continue
            self.name_builders[fn.name] = NameBuilder(fn.name, fn.params, self._unmask(src, start, stop))

    def _unmask(self, src: CppSource, start: int, stop: int) -> str:
        return src.code[start:stop]

    def _collect_wrappers(self, src: CppSource, parser: CppParser) -> None:
        for read in self._iter_raw_reads(src):
            pos, arg_start, arg_end = read
            fn = self._innermost_callable(parser, pos)
            if fn is None or not fn.name:
                continue
            expr = src.code[arg_start:arg_end]
            parts = self._resolve_parts(src, expr, fn.params)
            if parts is None:
                continue
            slots = [index for index, part in enumerate(parts) if part == "\0"]
            if not slots:
                continue
            # Which parameter fills the slot?
            slot_param = self._slot_param(expr, fn.params)
            if slot_param is None:
                continue
            self.wrappers[fn.name] = CppWrapper(fn.name, fn.params.index(slot_param), parts)

    def _slot_param(self, expr: str, params: List[str]) -> Optional[str]:
        for token in re.findall(r"[A-Za-z_]\w*", expr):
            if token in params:
                return token
        return None

    # -- Name resolution -------------------------------------------------------

    def _split_top(self, expr: str, sep: str) -> List[str]:
        parts = []
        depth = 0
        current = []
        in_str = False
        for index, ch in enumerate(expr):
            if ch == '"' and (index == 0 or expr[index - 1] != "\\"):
                in_str = not in_str
            if not in_str:
                if ch in "([{<":
                    depth += 1 if ch != "<" else 0
                elif ch in ")]}":
                    depth -= 1
                if ch == sep and depth == 0:
                    parts.append("".join(current))
                    current = []
                    continue
            current.append(ch)
        parts.append("".join(current))
        return parts

    def _resolve_parts(self, src: CppSource, expr: str, slot_params: Sequence[str] = (), bindings: Optional[Dict[str, List[Optional[str]]]] = None, depth: int = 0) -> Optional[List[Optional[str]]]:
        """Resolve a name expression into literal parts, None for unknown, '\\0' for a slot."""
        if depth > 4:
            return [None]
        expr = expr.strip()
        while True:
            m = re.fullmatch(r"(?:std::string(?:_view)?|static_cast<\s*std::string\s*>)\s*\((.*)\)", expr, flags=re.S)
            if m:
                expr = m.group(1).strip()
                continue
            m = re.fullmatch(r"\((.*)\)", expr, flags=re.S)
            if m and _match_forward(expr, 0, "(", ")") == len(expr) - 1:
                expr = m.group(1).strip()
                continue
            break
        expr = re.sub(r"\.c_str\(\)\s*$", "", expr).strip()
        pieces = self._split_top(expr, "+")
        out: List[Optional[str]] = []
        for piece in pieces:
            piece = piece.strip()
            if not piece:
                continue
            lit = re.fullmatch(r'(?:"(?:[^"\\]|\\.)*"\s*)+', piece)
            if lit:
                out.append("".join(re.findall(r'"((?:[^"\\]|\\.)*)"', piece)))
                continue
            if bindings is not None and piece in bindings:
                out.extend(bindings[piece])
                continue
            if piece in slot_params:
                out.append("\0")
                continue
            ident = re.fullmatch(r"(?:[\w]+::)*([A-Za-z_]\w*)", piece)
            if ident and ident.group(1) in self.constants and self.constants[ident.group(1)] is not None:
                out.append(self.constants[ident.group(1)])
                continue
            call = re.fullmatch(r"(?:[\w]+::)*([A-Za-z_]\w*)\s*\((.*)\)", piece, flags=re.S)
            if call and call.group(1) in self.name_builders:
                builder = self.name_builders[call.group(1)]
                args = [a.strip() for a in self._split_top(call.group(2), ",")]
                inner_bindings: Dict[str, List[Optional[str]]] = {}
                for param, arg in zip(builder.params, args):
                    resolved = self._resolve_parts(src, arg, slot_params, bindings, depth + 1)
                    inner_bindings[param] = resolved if resolved is not None else [None]
                resolved = self._resolve_parts(src, builder.expression, (), inner_bindings, depth + 1)
                out.extend(resolved if resolved is not None else [None])
                continue
            out.append(None)
        return out

    def resolve_name(self, src: CppSource, expr: str) -> Optional[str]:
        parts = self._resolve_parts(src, expr)
        if parts is None:
            return None
        if any(part == "\0" for part in parts):
            return None
        return _wildcard_join(parts)

    # -- Reads -----------------------------------------------------------------

    def _iter_raw_reads(self, src: CppSource):
        """Yield (callee position, arg start, arg end) of direct Configurator reads."""
        pattern = re.compile(r"\b(?:GetParameter|get_parameter)\s*\(")
        for mm in pattern.finditer(src.masked):
            open_paren = mm.end() - 1
            close = _match_forward(src.masked, open_paren, "(", ")")
            yield mm.start(), open_paren + 1, close

    def _receiver(self, src: CppSource, pos: int) -> str:
        before = src.masked[max(0, pos - 80):pos]
        m = re.search(r"([\w\]\)]+(?:\s*(?:->|\.)\s*[\w]+)*)\s*(?:->|\.)\s*$", before)
        return m.group(1) if m else ""

    def _innermost_callable(self, parser: CppParser, pos: int) -> Optional[Callable]:
        best = None
        for fn in parser.callables:
            if fn.body[0] < pos < fn.body[1]:
                if best is None or fn.body[0] > best.body[0]:
                    best = fn
        return best

    def _reads_in(self, src: CppSource, parser: CppParser, start: int, end: int, exclude: List[Tuple[int, int]]):
        """Reads in [start, end) outside excluded (lambda body) spans.

        Yields (position, parameter-name-or-pattern, resolved, expression)."""
        cache = self._read_cache.get(src.rel)
        if cache is None:
            cache = sorted(self._compute_reads(src, parser, 0, len(src.masked), []), key=lambda r: r[0])
            self._read_cache[src.rel] = cache
            self._read_positions[src.rel] = [r[0] for r in cache]
        positions = self._read_positions[src.rel]
        index = bisect.bisect_left(positions, start)
        while index < len(cache) and cache[index][0] < end:
            read = cache[index]
            index += 1
            if any(a <= read[0] <= b for a, b in exclude):
                continue
            yield read

    def _compute_reads(self, src: CppSource, parser: CppParser, start: int, end: int, exclude: List[Tuple[int, int]]):
        def excluded(p):
            return any(a <= p <= b for a, b in exclude)

        for pos, arg_start, arg_end in self._iter_raw_reads(src):
            if not (start <= pos < end) or excluded(pos):
                continue
            expr = src.code[arg_start:arg_end]
            receiver = self._receiver(src, pos)
            fn = self._innermost_callable(parser, pos)
            params = fn.params if fn else []
            # Inside a wrapper: the name is a parameter, the caller resolves it.
            if fn is not None and fn.name in self.wrappers:
                if self._slot_param(expr, params) is not None:
                    continue
            name = self.resolve_name(src, expr)
            matches = self.matcher.match(name)
            config_receiver = bool(re.search(r"config|params", receiver, flags=re.I))
            if not matches:
                if name is not None and name.startswith("/") and "*" not in name and config_receiver:
                    # A name that is not in the schema is not a managed parameter.
                    continue
                if not config_receiver:
                    continue
                if name is not None and not name.startswith("/") and "*" not in name:
                    continue
                yield pos, name or f"?{expr.strip()}", False, expr
                continue
            yield pos, name, True, expr
        # Wrapper calls.
        for wrapper in self.wrappers.values():
            for mm in re.finditer(r"(?<![\w.>:])" + re.escape(wrapper.name) + r"\s*\(", src.masked[start:end]):
                pos = start + mm.start()
                if excluded(pos):
                    continue
                fn = self._innermost_callable(parser, pos)
                if fn is not None and fn.name == wrapper.name:
                    continue
                open_paren = start + mm.end() - 1
                close = _match_forward(src.masked, open_paren, "(", ")")
                args = self._split_top(src.code[open_paren + 1:close], ",")
                if wrapper.arg_index >= len(args):
                    continue
                arg_parts = self._resolve_parts(src, args[wrapper.arg_index])
                parts: List[Optional[str]] = []
                for part in wrapper.template:
                    if part == "\0":
                        parts.extend(arg_parts if arg_parts else [None])
                    else:
                        parts.append(part)
                name = _wildcard_join(parts)
                if not self.matcher.match(name):
                    if name and "*" not in name and name.startswith("/"):
                        continue
                    yield pos, name or f"?{args[wrapper.arg_index].strip()}", False, "\0wrapper"
                    continue
                yield pos, name, True, "\0wrapper"

    def _derived_calls_in(self, src: CppSource, start: int, end: int, exclude, own: Optional[Callable]):
        names = sorted(name for name, parameters in self.derived.items() if parameters)
        if not names:
            return
        key = (src.rel, tuple(names))
        hits = self._derived_cache.get(key)
        if hits is None:
            pattern = re.compile(r"(?<![\w])(" + "|".join(re.escape(n) for n in names) + r")\s*\(")
            hits = [(mm.start(), mm.group(1)) for mm in pattern.finditer(src.masked)]
            self._derived_cache = {k: v for k, v in self._derived_cache.items() if k[1] == key[1]}
            self._derived_cache[key] = hits
        index = bisect.bisect_left(hits, (start, ""))
        while index < len(hits) and hits[index][0] < end:
            pos, name = hits[index]
            index += 1
            if any(a <= pos <= b for a, b in exclude):
                continue
            if own is not None and own.name == name:
                continue
            yield pos, self.derived[name], name

    # -- Statement analysis ------------------------------------------------------

    def analyze(self) -> None:
        # Fixed point over derived functions (return values carrying parameters).
        for _ in range(6):
            before = ({k: set(v) for k, v in self.derived.items()}, {k: set(v) for k, v in self.param_summaries.items()})
            self._run(record=False)
            if before == (self.derived, self.param_summaries):
                break
        self._run(record=True)

    def _run(self, record: bool) -> None:
        if record:
            self.violations = []
            self.reads_found = 0
        for src in self.sources:
            parser = self.parsers[src.rel]
            for fn in parser.callables:
                fn.taint = {}
                fn.taint_lines = {}
                if not fn.is_lambda and fn.name and fn.name not in COMMON_FUNCTION_NAMES:
                    # A parameter of the function is followed like a read: a store
                    # of it makes the function keep that argument.
                    for index, param in enumerate(fn.params):
                        fn.taint[param] = {f"{PSEUDO}{fn.name}#{index}"}
            # Declarations first so locals are known regardless of order.
            for stmt in parser.statements:
                self._collect_locals(src, stmt)
            for stmt in parser.statements:
                self._analyze_statement(src, parser, stmt, record)

    def _own_text(self, src: CppSource, stmt: Statement) -> str:
        """Statement text with nested lambda bodies blanked."""
        chars = list(src.masked[stmt.start:stmt.end])
        for _, body_open, body_close in stmt.lambdas:
            for k in range(body_open - stmt.start + 1, min(len(chars), body_close - stmt.start)):
                if chars[k] != "\n":
                    chars[k] = " "
        return "".join(chars)

    _DECL_RE = re.compile(
        r"^(?P<type>(?:[A-Za-z_][\w]*)(?:\s*::\s*[A-Za-z_]\w*)*(?:\s*<.*>)?(?:\s*::\s*[A-Za-z_]\w*)*)"
        r"(?:\s*(?:const\b|\*|&&|&))*\s*(?<=[\s\*&>])(?P<name>[A-Za-z_]\w*)\s*(?:\[[^\]]*\])?$",
        flags=re.S,
    )

    def _strip_decl_prefix(self, lhs: str) -> Tuple[str, bool]:
        lhs = lhs.strip()
        lhs = re.sub(r"^(?:(?:public|private|protected)\s*:(?!:)\s*|case\s+[^:]+:(?!:)\s*|default\s*:(?!:)\s*)+", "", lhs)
        is_static = False
        while True:
            m = re.match(r"^(\w+)\s+", lhs)
            if m and m.group(1) in CPP_DECL_QUALIFIERS:
                if m.group(1) in ("static", "thread_local"):
                    is_static = True
                lhs = lhs[m.end():]
                continue
            break
        return lhs, is_static

    def _declared_name(self, lhs: str) -> Tuple[Optional[str], bool]:
        stripped, is_static = self._strip_decl_prefix(lhs)
        bm = re.match(r"^auto\s*&{0,2}\s*\[([^\]]*)\]$", stripped)
        if bm:
            return bm.group(1).split(",")[0].strip(), is_static
        m = self._DECL_RE.match(stripped)
        if not m:
            return None, is_static
        first = re.match(r"[A-Za-z_]\w*", m.group("type")).group(0)
        if first in CPP_KEYWORDS or first in ("return", "co_return", "throw", "delete", "goto"):
            return None, is_static
        return m.group("name"), is_static

    def _top_level_assign(self, own: str) -> Optional[int]:
        """Offset of the top-level assignment operator ('=' or the '=' of 'op=')."""
        depth = 0
        for index, ch in enumerate(own):
            if ch in "([{":
                depth += 1
            elif ch in ")]}":
                depth -= 1
            elif ch == "=" and depth == 0:
                prev = own[index - 1] if index > 0 else ""
                nxt = own[index + 1] if index + 1 < len(own) else ""
                if nxt == "=" or prev in "=!<>":
                    if prev in "<>" and index > 1 and own[index - 2] == prev:
                        return index  # <<= or >>=
                    continue
                return index
        return None

    def _collect_locals(self, src: CppSource, stmt: Statement) -> None:
        if stmt.callable is None or stmt.scope != "code" or stmt.is_header:
            return
        own = self._own_text(src, stmt).strip().rstrip(";")
        assign = self._top_level_assign(own)
        lhs = own[:assign] if assign is not None else own
        if assign is None:
            # Type name(args) / Type name{args}
            pm = re.match(r"^(.*?[\w>\*&\s])\s*[\(\{]", lhs, flags=re.S)
            if pm:
                lhs = pm.group(1)
        parts = self._split_top(lhs, ",")
        name, _ = self._declared_name(parts[0])
        if name:
            stmt.callable.locals.add(name)
            for extra in parts[1:]:
                em = re.match(r"^\s*[\*&]*\s*([A-Za-z_]\w*)", extra)
                if em:
                    stmt.callable.locals.add(em.group(1))

    def _lhs_root(self, lhs: str) -> Tuple[str, str]:
        """Return (kind, root) for an lvalue: member, local-or-unknown root."""
        lhs = lhs.strip()
        lhs = re.sub(r"^[\*\(\s]+", "", lhs)
        if lhs.startswith("this->") or lhs.startswith("this ->"):
            root = re.match(r"this\s*->\s*([A-Za-z_]\w*)", lhs)
            return "member", root.group(1) if root else lhs
        m = re.match(r"(?:[A-Za-z_]\w*::)*([A-Za-z_]\w*)", lhs)
        if not m:
            return "unknown", lhs
        return "name", m.group(1)

    def _is_member_name(self, name: str) -> bool:
        return (name.endswith("_") and not name.endswith("__")) or name.startswith("m_")

    def _enclosing_groups(self, own: str, offset: int, limit: int = 0):
        """Groups ((), [], {}) that contain offset, innermost first.

        Each is (opener, callee, receiver, open_index, is_new, templated)."""
        groups = []
        depth = 0
        for index in range(offset - 1, max(limit, 0) - 1, -1):
            ch = own[index]
            if ch in ")]}":
                depth += 1
            elif ch in "([{":
                if depth > 0:
                    depth -= 1
                    continue
                callee = ""
                receiver = ""
                is_new = False
                templated = False
                if ch in "({":
                    before = own[:index]
                    m = re.search(r"([A-Za-z_]\w*)\s*(<[^;(){}]*?>)?\s*$", before)
                    if m:
                        callee = m.group(1)
                        templated = bool(m.group(2))
                        head = before[:m.start()]
                        rm = re.search(r"([\w\]\)]+(?:\s*(?:->|\.)\s*\w+)*)\s*(?:->|\.)\s*$", head)
                        receiver = rm.group(1) if rm else ""
                        is_new = bool(re.search(r"\bnew\s+(?:[\w]+\s*::\s*)*$", head))
                groups.append((ch, callee, receiver, index, is_new, templated))
        return groups

    def _transparent_callee(self, callee: str, templated: bool) -> bool:
        return (
            callee in CPP_TRANSPARENT_CALLS
            or callee in self.types
            or templated
            or bool(CONFIG_TYPE_RE.search(callee))
        )

    def _segment(self, text: str, offset: int, start: int, stop: int) -> str:
        return self._segment_with_index(text, offset, start, stop)[0]

    def _segment_with_index(self, text: str, offset: int, start: int, stop: int) -> Tuple[str, int]:
        """The comma-separated argument of text[start:stop] that contains offset, and its index."""
        depth = 0
        seg_start = start
        seg_index = 0
        index = start
        while index < stop:
            ch = text[index]
            if ch in "([{":
                depth += 1
            elif ch in ")]}":
                if depth == 0:
                    stop = index
                    break
                depth -= 1
            elif ch == "," and depth == 0:
                if index >= offset:
                    return text[seg_start:index], seg_index
                seg_start = index + 1
                seg_index += 1
            index += 1
        return text[seg_start:stop], seg_index

    def _pure(self, text: str, fn: Optional[Callable]) -> bool:
        """True when text combines only parameter values, literals and constants.

        A parameter mixed with runtime state (a member, a local that is not a
        parameter value, a function result) is a computation, not the value."""
        for mm in re.finditer(r"(?<![\w.>:])([A-Za-z_]\w*)\b(?!\s*::)", text):
            token = mm.group(1)
            if re.fullmatch(r"_+", token):
                continue
            if token in CPP_PURE_TOKENS or token in CPP_TRANSPARENT_CALLS or token in self.types:
                continue
            if token in self.constants or re.fullmatch(r"k[A-Z]\w*|[A-Z][A-Z0-9_]+", token):
                continue
            if fn is not None and fn.tainted(token):
                continue
            return False
        return True

    def _neutralize(self, own: str, stmt_start: int, positions: Iterable[int]) -> str:
        """Blank each read or derived call (with its receiver and accessor chain)."""
        chars = list(own)
        for pos in positions:
            rel = pos - stmt_start
            if rel < 0 or rel >= len(own):
                continue
            open_paren = own.find("(", rel)
            if open_paren < 0:
                continue
            end = _match_forward(own, open_paren, "(", ")") + 1
            while True:
                mm = re.match(r"\s*(?:\.|->)\s*[A-Za-z_]\w*(?:\s*<[^;()]*?>)?\s*(?:\(\s*\))?", own[end:])
                if not mm or not mm.group(0).strip():
                    break
                end += mm.end()
            begin = rel
            while True:
                mm = re.search(r"(?:[\w\]\)]+|this)\s*(?:->|\.)\s*$", own[:begin])
                if not mm:
                    break
                begin = mm.start()
            for k in range(begin, end):
                if chars[k] != "\n":
                    chars[k] = "_"
        return "".join(chars)

    def _flow(self, own: str, offset: int, fn: Optional[Callable], limit: int = 0) -> Tuple[str, str]:
        """How the value at offset reaches the statement level.

        own must be neutralized (reads blanked). Returns ('value', '') when the
        value passes only through arithmetic with literals or other parameter
        values, casts, durations, aggregate initialisation and constructors of
        package types; ('sink', callee) when it goes into a long-lived object;
        ('member-method', target) / ('local-method', root) when a storing method
        keeps it; ('opaque', callee) when an ordinary function, a condition or a
        computation with runtime state consumes it."""
        for opener, callee, receiver, index, is_new, templated in self._enclosing_groups(own, offset, limit):
            if opener == "[":
                return "opaque", "[]"
            close = {"(": ")", "{": "}"}[opener]
            stop = _match_forward(own, index, opener, close)
            segment, arg_index = self._segment_with_index(own, offset, index + 1, stop)
            if not self._pure(segment, fn):
                return "opaque", "computation"
            if not callee:
                continue
            if callee in CPP_KEYWORDS or callee.isupper():
                return "opaque", callee
            if is_new or callee.rstrip("_") in SINK_CALLS:
                return "sink", "new" if is_new else callee.rstrip("_")
            if callee in self.types and not receiver and not CONFIG_TYPE_RE.search(callee):
                # A value type built from a parameter and runtime state (a
                # reference, a state) is a computation; one built only from
                # parameter values still carries them.
                if not self._pure(own[index + 1:stop], fn):
                    return "opaque", "computation"
                continue
            if arg_index in self.param_summaries.get(callee, ()) and callee not in COMMON_FUNCTION_NAMES:
                return "sink", callee
            if receiver and STORING_METHOD_RE.match(callee):
                kind, root = self._lhs_root(receiver)
                if kind == "member" or (kind == "name" and self._is_member_name(root)):
                    return "member-method", f"{root}.{callee}"
                if kind == "name" and fn is not None and fn.is_local(root):
                    return "local-method", root
                return "opaque", callee
            if receiver:
                return "opaque", callee
            if opener == "{" or self._transparent_callee(callee, templated):
                continue
            return "opaque", callee
        top = self._segment(own, offset, limit, len(own))
        top = re.sub(r"^\s*(?:co_)?return\b", "", top).rstrip().rstrip(";")
        if not self._pure(top, fn):
            return "opaque", "computation"
        return "value", ""

    def _analyze_statement(self, src: CppSource, parser: CppParser, stmt: Statement, record: bool) -> None:
        own = self._own_text(src, stmt)
        exclude = [(b, c) for _, b, c in stmt.lambdas]
        fn = stmt.callable
        flows: List[Tuple[int, Set[str], int, str]] = []  # (absolute position, parameters, read line, via)
        for pos, name, resolved, expr in self._reads_in(src, parser, stmt.start, stmt.end, exclude):
            if expr == "\0wrapper" and (stmt.scope != "code" or stmt.is_header):
                continue  # a declaration of the wrapper, not a call
            flows.append((pos, {name}, _line_of(src.text, pos), name))
            if record:
                self.reads_found += 1
        if stmt.scope == "code" or stmt.is_header:
            for pos, params, fname in self._derived_calls_in(src, stmt.start, stmt.end, exclude, fn):
                flows.append((pos, set(params), _line_of(src.text, pos), f"{fname}()"))
        if fn is not None:
            for token in sorted(set(re.findall(r"(?<![\w.>])([A-Za-z_]\w*)\b(?!\s*::)", own))):
                hit = fn.tainted(token)
                if not hit:
                    continue
                for mm in re.finditer(r"(?<![\w.>])" + re.escape(token) + r"\b(?!\s*::)", own):
                    method = re.match(r"\s*(?:->|\.)\s*([A-Za-z_]\w*)\s*\(", own[mm.end():])
                    if method and method.group(1) not in VALUE_ACCESSORS:
                        continue  # a method of the object computes something else
                    flows.append((stmt.start + mm.start(), set(hit), fn.taint_lines.get(token, 0), token))
            # Lambdas that capture tainted locals behave like the captured value.
            for capture, body_open, body_close in stmt.lambdas:
                body = src.masked[capture:body_close + 1]
                captured: Set[str] = set()
                names = []
                for token in sorted(set(re.findall(r"(?<![\w.>])([A-Za-z_]\w*)\b", body))):
                    hit = fn.tainted(token)
                    if hit:
                        captured |= hit
                        names.append(token)
                if captured:
                    flows.append((capture, captured, 0, "lambda capturing " + ", ".join(sorted(names))))
        if not flows:
            return
        call_positions = [pos for pos, _, _, via in flows if not (fn is not None and fn.tainted(via))]
        own = self._neutralize(own, stmt.start, call_positions)

        def emit(kind: str, target: str, params: Set[str], at: int, read_line: int, detail: str = "") -> None:
            line = _line_of(src.text, at)
            for parameter in sorted(params):
                if parameter.startswith(PSEUDO):
                    name, _, index = parameter[1:].rpartition("#")
                    self.param_summaries.setdefault(name, set()).add(int(index))
                    continue
                if not record:
                    continue
                self.violations.append(Violation(
                    self.package, src.rel, line, parameter, kind, target, read_line or line, detail,
                ))

        def taint(name: str, params: Set[str], read_line: int) -> None:
            fn.taint.setdefault(name, set()).update(params)
            fn.taint_lines.setdefault(name, read_line)

        if stmt.is_header:
            header_fn = next((c for c in parser.callables if c.header_span == (stmt.start, stmt.end) and not c.is_lambda), None)
            colon = re.search(r"\)\s*(?:const\s*)?(?:noexcept\s*)?:(?!:)", own) if header_fn is not None else None
            for pos, params, read_line, via in flows:
                rel = pos - stmt.start
                if colon and rel > colon.end():
                    groups = self._enclosing_groups(own, rel, colon.end())
                    if groups:
                        outer = groups[-1]
                        kind, _ = self._flow(own, rel, fn, outer[3] + 1)
                        if kind in ("value", "sink"):
                            emit("initializer", outer[1], params, pos, read_line, via)
                    continue
                kind, target = self._flow(own, rel, fn)
                if kind == "sink":
                    emit("sink:" + target, target, params, pos, read_line, via)
                elif kind == "member-method":
                    emit("member", target, params, pos, read_line, via)
            return

        if stmt.scope in ("file", "namespace", "class"):
            assign = self._top_level_assign(own)
            name = None
            if assign is not None:
                name, _ = self._declared_name(own[:assign])
            for pos, params, read_line, via in flows:
                emit("member" if stmt.scope == "class" else "global", name or own.strip()[:40], params, pos, read_line, via)
            return

        if fn is None:
            return

        if re.match(r"^\s*(?:co_)?return\b", own):
            if fn.name and fn.name not in COMMON_FUNCTION_NAMES and len(fn.name) >= 4 and fn.name not in self.wrappers:
                for pos, params, read_line, via in flows:
                    kind, _ = self._flow(own, pos - stmt.start, fn)
                    if kind in ("value", "sink"):
                        real = {p for p in params if not p.startswith(PSEUDO)}
                        if real:
                            self.derived.setdefault(fn.name, set()).update(real)
            return

        assign = self._top_level_assign(own)
        if assign is not None and assign > 0 and own[assign - 1] in "+-*/%&|^<>":
            return  # x op= value updates state with the value; nothing is kept
        if assign is not None:
            lhs = own[:assign]
            declared, is_static = self._declared_name(lhs)
            for pos, params, read_line, via in flows:
                rel = pos - stmt.start
                if rel <= assign:
                    continue
                kind, target = self._flow(own, rel, fn, assign + 1)
                if kind == "opaque":
                    continue
                if kind == "member-method":
                    emit("member", target, params, pos, read_line, via)
                    continue
                if kind == "local-method":
                    taint(target, params, read_line)
                    continue
                if declared is not None:
                    if is_static:
                        emit("static", declared, params, pos, read_line, via)
                    else:
                        taint(declared, params, read_line)
                        fn.locals.add(declared)
                    continue
                lkind, root = self._lhs_root(lhs)
                if root in self.state_members:
                    continue  # a counter or estimate the code also steps: state, not a copy
                if lkind == "member" or (lkind == "name" and self._is_member_name(root)):
                    emit("member" if kind == "value" else "sink:" + target, root, params, pos, read_line, via)
                elif lkind == "name" and fn.is_local(root):
                    taint(root, params, read_line)
                elif lkind == "name":
                    emit("member", root, params, pos, read_line, via + " (assigned to a non-local)")
            return

        # Declaration with constructor arguments: Type name(args) / Type name{args}.
        pm = re.match(r"^(\s*[^;]*?[\w>\*&\s])\s*([\(\{])", own, flags=re.S)
        if pm:
            declared, is_static = self._declared_name(pm.group(1))
            if declared is not None:
                open_index = pm.start(2)
                for pos, params, read_line, via in flows:
                    rel = pos - stmt.start
                    if rel <= open_index:
                        continue
                    kind, target = self._flow(own, rel, fn, open_index + 1)
                    if kind in ("value", "sink"):
                        if is_static:
                            emit("static", declared, params, pos, read_line, via)
                        else:
                            taint(declared, params, read_line)
                return

        # Expression statement.
        for pos, params, read_line, via in flows:
            kind, target = self._flow(own, pos - stmt.start, fn)
            if kind == "sink":
                emit("sink:" + target, target, params, pos, read_line, via)
            elif kind == "member-method":
                emit("member", target, params, pos, read_line, via)
            elif kind == "local-method":
                taint(target, params, read_line)


###############################################################################
# Python analysis
###############################################################################


PY_SINK_CALLS = SINK_CALLS | {"create_rate"}
PY_TRANSPARENT_CALLS = {
    "float", "int", "bool", "str", "abs", "min", "max", "round", "list", "tuple", "dict",
    "set", "frozenset", "sorted", "Duration", "deque", "array", "radians", "degrees",
}


def _py_callee(call: ast.Call) -> Optional[str]:
    if isinstance(call.func, ast.Attribute):
        return call.func.attr
    if isinstance(call.func, ast.Name):
        return call.func.id
    return None


def _py_root(node: ast.AST) -> ast.AST:
    while isinstance(node, (ast.Attribute, ast.Subscript, ast.Call)):
        node = node.func if isinstance(node, ast.Call) else node.value
    return node


class PyModuleAnalyzer:
    def __init__(self, package: str, rel: str, text: str, matcher: NameMatcher, wrappers: Dict[str, Tuple[int, List[Optional[str]]]]):
        self.package = package
        self.rel = rel
        self.text = text
        self.matcher = matcher
        self.wrappers = wrappers
        self.violations: List[Violation] = []
        self.reads_found = 0
        self.tree = ast.parse(text)
        self.parents: Dict[ast.AST, ast.AST] = {}
        for parent in ast.walk(self.tree):
            for child in ast.iter_child_nodes(parent):
                self.parents[child] = parent
        self.constants: Dict[str, Optional[str]] = {}
        self.derived: Dict[str, Set[str]] = {}
        self._collect_constants()

    def _collect_constants(self) -> None:
        for node in ast.walk(self.tree):
            if isinstance(node, ast.Assign) and len(node.targets) == 1:
                target = node.targets[0]
                name = target.id if isinstance(target, ast.Name) else (target.attr if isinstance(target, ast.Attribute) else None)
                if name and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str):
                    if name in self.constants and self.constants[name] != node.value.value:
                        self.constants[name] = None
                    else:
                        self.constants[name] = node.value.value

    def resolve_parts(self, node: ast.AST, slot_params: Sequence[str] = ()) -> List[Optional[str]]:
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            return [node.value]
        if isinstance(node, ast.Name):
            if node.id in slot_params:
                return ["\0"]
            if self.constants.get(node.id) is not None:
                return [self.constants[node.id]]
            return [None]
        if isinstance(node, ast.Attribute) and self.constants.get(node.attr) is not None:
            return [self.constants[node.attr]]
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
            return self.resolve_parts(node.left, slot_params) + self.resolve_parts(node.right, slot_params)
        if isinstance(node, ast.JoinedStr):
            out: List[Optional[str]] = []
            for value in node.values:
                if isinstance(value, ast.Constant):
                    out.append(str(value.value))
                elif isinstance(value, ast.FormattedValue):
                    out.extend(self.resolve_parts(value.value, slot_params))
            return out
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "str" and node.args:
            return self.resolve_parts(node.args[0], slot_params)
        return [None]

    # -- Reads ---------------------------------------------------------------

    def _read_of(self, call: ast.Call, fn_params: Sequence[str]) -> Optional[str]:
        func = call.func
        if isinstance(func, ast.Attribute) and func.attr in READ_METHODS_PY and call.args:
            receiver = ast.unparse(func.value)
            parts = self.resolve_parts(call.args[0], fn_params)
            if "\0" in parts:
                return None  # inside a wrapper: the caller is the read
            name = _wildcard_join(parts)
            if self.matcher.match(name):
                return name
            if re.search(r"config", receiver, flags=re.I):
                if name is not None and "*" not in name:
                    return None
                return name or f"?{ast.unparse(call.args[0])}"
            return None
        wname = _py_callee(call)
        if wname in self.wrappers:
            index, template = self.wrappers[wname]
            if index < len(call.args):
                arg_parts = self.resolve_parts(call.args[index])
                parts: List[Optional[str]] = []
                for part in template:
                    parts.extend(arg_parts if part == "\0" else [part])
                name = _wildcard_join(parts)
                if self.matcher.match(name):
                    return name
                if name is not None and "*" not in name:
                    return None
                return name or f"?{ast.unparse(call.args[index])}"
        return None

    def collect_wrappers(self) -> Dict[str, Tuple[int, List[Optional[str]]]]:
        found = {}
        for fn in ast.walk(self.tree):
            if not isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
                continue
            params = [a.arg for a in fn.args.args]
            for call in ast.walk(fn):
                if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute) and call.func.attr in READ_METHODS_PY and call.args:
                    parts = self.resolve_parts(call.args[0], params)
                    if "\0" in parts:
                        slot = next((n.id for n in ast.walk(call.args[0]) if isinstance(n, ast.Name) and n.id in params), None)
                        if slot is not None:
                            offset = 1 if params and params[0] in ("self", "cls") else 0
                            found[fn.name] = (params.index(slot) - offset, parts)
        return found

    # -- Flows -----------------------------------------------------------------

    def _sources(self, expr: ast.AST, taint: Dict[str, Set[str]], params: Sequence[str]):
        """(node, parameters, read line, via) for reads, derived calls and tainted
        names in expr; a lambda counts as the value it captures."""
        out = []
        stack = [expr]
        while stack:
            current = stack.pop()
            if isinstance(current, ast.Lambda):
                captured: Set[str] = set()
                names = []
                for inner in ast.walk(current.body):
                    if isinstance(inner, ast.Name) and inner.id in taint:
                        captured |= taint[inner.id]
                        names.append(inner.id)
                if captured:
                    out.append((current, captured, current.lineno, "lambda capturing " + ", ".join(sorted(set(names)))))
                stack.extend(current.args.defaults)
                continue
            if isinstance(current, ast.Call):
                read = self._read_of(current, params)
                if read is not None:
                    self.reads_found += 1
                    out.append((current, {read}, current.lineno, read))
                    continue
                fname = _py_callee(current)
                if fname in self.derived and self.derived[fname]:
                    out.append((current, set(self.derived[fname]), current.lineno, f"{fname}()"))
            if isinstance(current, ast.Name) and current.id in taint and isinstance(current.ctx, ast.Load):
                parent = self.parents.get(current)
                grand = self.parents.get(parent) if parent is not None else None
                if (
                    isinstance(parent, ast.Attribute)
                    and isinstance(grand, ast.Call)
                    and grand.func is parent
                    and parent.attr not in VALUE_ACCESSORS
                ):
                    stack.extend(ast.iter_child_nodes(current))
                    continue  # a method of the object computes something else
                out.append((current, set(taint[current.id]), current.lineno, current.id))
            stack.extend(ast.iter_child_nodes(current))
        return out

    def _pure(self, node: ast.AST, taint: Dict[str, Set[str]], params: Sequence[str]) -> bool:
        """True when node combines only parameter values, literals and constants."""
        if isinstance(node, ast.Constant):
            return True
        if isinstance(node, ast.Name):
            return node.id in taint or node.id in self.constants or node.id.isupper()
        if isinstance(node, ast.Call):
            if self._read_of(node, params) is not None:
                return True
            callee = _py_callee(node)
            if callee in self.derived and self.derived[callee]:
                return True
            if callee in PY_TRANSPARENT_CALLS:
                return all(self._pure(arg, taint, params) for arg in list(node.args) + [kw.value for kw in node.keywords])
            return False
        if isinstance(node, ast.Attribute):
            return self._pure(node.value, taint, params)
        if isinstance(node, (ast.BinOp, ast.BoolOp, ast.Compare, ast.UnaryOp, ast.IfExp, ast.Tuple,
                             ast.List, ast.Set, ast.Dict, ast.JoinedStr, ast.FormattedValue, ast.Subscript,
                             ast.Starred, ast.keyword)):
            return all(self._pure(child, taint, params) for child in ast.iter_child_nodes(node)
                       if not isinstance(child, (ast.operator, ast.boolop, ast.cmpop, ast.unaryop, ast.expr_context)))
        return False

    def _flow(self, node: ast.AST, top: ast.AST, taint: Optional[Dict[str, Set[str]]] = None, params: Sequence[str] = ()) -> Tuple[str, str]:
        """How node's value reaches top (see CppPackageAnalyzer._flow)."""
        taint = taint or {}
        child = node
        current = self.parents.get(node)
        while current is not None and child is not top:
            if isinstance(current, ast.IfExp) and child is current.test:
                return "opaque", "condition"
            if isinstance(current, (ast.BinOp, ast.BoolOp, ast.Compare, ast.IfExp)):
                for sibling in ast.iter_child_nodes(current):
                    if sibling is child or isinstance(sibling, (ast.operator, ast.boolop, ast.cmpop)):
                        continue
                    if isinstance(current, ast.IfExp) and sibling is current.test:
                        continue
                    if not self._pure(sibling, taint, params):
                        return "opaque", "computation"
            if isinstance(current, ast.Call):
                if child is current.func:
                    pass  # e.g. read.value(), method on the value
                else:
                    callee = _py_callee(current) or ""
                    if callee in PY_SINK_CALLS:
                        return "sink", callee
                    if isinstance(current.func, ast.Attribute) and STORING_METHOD_RE.match(callee):
                        root = _py_root(current.func.value)
                        if isinstance(root, ast.Name) and root.id in ("self", "cls") and root is not current.func.value:
                            return "member-method", f"{ast.unparse(current.func.value)}.{callee}"
                        if isinstance(root, ast.Name):
                            return "local-method", root.id
                        return "opaque", callee
                    if callee in PY_TRANSPARENT_CALLS or (callee[:1].isupper() and not callee.isupper()):
                        pass
                    else:
                        return "opaque", callee
            elif isinstance(current, ast.Subscript) and child is current.slice:
                return "opaque", "[]"
            elif isinstance(current, (ast.comprehension, ast.Lambda, ast.Compare)) and child is not getattr(current, "body", None):
                if isinstance(current, ast.Compare):
                    pass
            child = current
            if current is top:
                break
            current = self.parents.get(current)
        return "value", ""

    # -- Walk ------------------------------------------------------------------

    def analyze(self) -> None:
        for _ in range(3):
            before = {k: set(v) for k, v in self.derived.items()}
            self.violations = []
            self.reads_found = 0
            self._walk_body(self.tree.body, scope="module", fn=None, taint={}, globals_=set(), params=[])
            if before == self.derived:
                break

    def _emit(self, kind: str, target: str, params: Set[str], node: ast.AST, read_line: int, detail: str = "") -> None:
        for parameter in sorted(params):
            self.violations.append(Violation(self.package, self.rel, getattr(node, "lineno", 0), parameter, kind, target, read_line, detail))

    def _walk_body(self, body, scope, fn, taint, globals_, params) -> None:
        for stmt in body:
            self._walk_stmt(stmt, scope, fn, taint, globals_, params)

    def _store(self, target: ast.AST, scope: str, globals_: Set[str], taint, ps: Set[str], stmt, read_line, via, kind="value", sink="") -> None:
        if isinstance(target, (ast.Tuple, ast.List)):
            for elt in target.elts:
                self._store(elt, scope, globals_, taint, ps, stmt, read_line, via, kind, sink)
            return
        if isinstance(target, ast.Starred):
            self._store(target.value, scope, globals_, taint, ps, stmt, read_line, via, kind, sink)
            return
        label = "member" if kind == "value" else "sink:" + sink
        if isinstance(target, ast.Name):
            if scope == "module" or target.id in globals_:
                self._emit("global", target.id, ps, stmt, read_line, via)
            elif scope == "class":
                self._emit("static", target.id, ps, stmt, read_line, via)
            else:
                taint.setdefault(target.id, set()).update(ps)
            return
        root = _py_root(target)
        if isinstance(root, ast.Name) and root.id in ("self", "cls"):
            first = None
            chain = target
            while isinstance(chain, (ast.Attribute, ast.Subscript)):
                if isinstance(chain, ast.Attribute) and chain.value is root:
                    first = chain.attr
                chain = chain.value
            self._emit(label, first or ast.unparse(target), ps, stmt, read_line, via)
            return
        if isinstance(root, ast.Name):
            if scope == "module" or root.id in globals_:
                self._emit("global", root.id, ps, stmt, read_line, via)
            else:
                taint.setdefault(root.id, set()).update(ps)

    def _walk_stmt(self, stmt, scope, fn, taint, globals_, params) -> None:
        if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
            fparams = [a.arg for a in stmt.args.args + stmt.args.kwonlyargs]
            if stmt.args.vararg:
                fparams.append(stmt.args.vararg.arg)
            g = {n for node in ast.walk(stmt) if isinstance(node, ast.Global) for n in node.names}
            inner_taint = {k: v for k, v in taint.items() if k not in fparams} if fn is not None else {}
            self._walk_body(stmt.body, "function", stmt, inner_taint, g, fparams)
            return
        if isinstance(stmt, ast.ClassDef):
            self._walk_body(stmt.body, "class", fn, {}, set(), [])
            return
        if isinstance(stmt, ast.AugAssign):
            return  # x op= value updates state with the value; nothing is kept
        if isinstance(stmt, (ast.Assign, ast.AnnAssign)):
            value = stmt.value
            if value is None:
                return
            targets = stmt.targets if isinstance(stmt, ast.Assign) else [stmt.target]
            for node, ps, read_line, via in self._sources(value, taint, params):
                kind, detail = self._flow(node, value, taint, params)
                if kind == "opaque":
                    continue
                if kind == "member-method":
                    self._emit("member", detail, ps, stmt, read_line, via)
                    continue
                if kind == "local-method":
                    taint.setdefault(detail, set()).update(ps)
                    continue
                for target in targets:
                    self._store(target, scope, globals_, taint, ps, stmt, read_line, via, kind, detail)
            return
        if isinstance(stmt, ast.Return):
            if stmt.value is not None and fn is not None and fn.name not in self.wrappers and fn.name not in COMMON_FUNCTION_NAMES:
                for node, ps, read_line, via in self._sources(stmt.value, taint, params):
                    kind, _ = self._flow(node, stmt.value, taint, params)
                    if kind in ("value", "sink"):
                        self.derived.setdefault(fn.name, set()).update(ps)
            return
        if isinstance(stmt, ast.Expr):
            for node, ps, read_line, via in self._sources(stmt.value, taint, params):
                kind, detail = self._flow(node, stmt.value, taint, params)
                if kind == "sink":
                    self._emit("sink:" + detail, detail, ps, stmt, read_line, via)
                elif kind == "member-method":
                    self._emit("member", detail, ps, stmt, read_line, via)
                elif kind == "local-method":
                    taint.setdefault(detail, set()).update(ps)
            return
        if isinstance(stmt, (ast.For, ast.AsyncFor)):
            for node, ps, read_line, via in self._sources(stmt.iter, taint, params):
                if self._flow(node, stmt.iter, taint, params)[0] == "value":
                    self._store(stmt.target, scope, globals_, taint, ps, stmt, read_line, via)
            self._walk_body(stmt.body, scope, fn, taint, globals_, params)
            self._walk_body(stmt.orelse, scope, fn, taint, globals_, params)
            return
        if isinstance(stmt, (ast.With, ast.AsyncWith)):
            for item in stmt.items:
                if item.optional_vars is not None:
                    for node, ps, read_line, via in self._sources(item.context_expr, taint, params):
                        if self._flow(node, item.context_expr, taint, params)[0] == "value":
                            self._store(item.optional_vars, scope, globals_, taint, ps, stmt, read_line, via)
            self._walk_body(stmt.body, scope, fn, taint, globals_, params)
            return
        for attr in ("body", "orelse", "finalbody"):
            if hasattr(stmt, attr):
                self._walk_body(getattr(stmt, attr), scope, fn, taint, globals_, params)
        if hasattr(stmt, "handlers"):
            for handler in stmt.handlers:
                self._walk_body(handler.body, scope, fn, taint, globals_, params)
        if hasattr(stmt, "cases"):
            for case in stmt.cases:
                self._walk_body(case.body, scope, fn, taint, globals_, params)


###############################################################################
# Markers
###############################################################################


@dataclass
class Marker:
    path: str
    line: int
    parameter: str
    callback: str


def find_markers(rel: str, text: str) -> List[Marker]:
    markers = []
    for index, line in enumerate(text.splitlines(), start=1):
        if "//" not in line and "#" not in line:
            continue
        m = MARKER_RE.search(line)
        if m:
            markers.append(Marker(rel, index, m.group("parameter"), m.group("callback")))
    return markers


@dataclass
class SnapshotMarker:
    path: str
    line: int
    parameter: str
    reason: str


def _comment_only(line: str) -> bool:
    stripped = line.strip()
    return stripped.startswith(("//", "#", "/*", "*"))


def find_snapshot_markers(rel: str, text: str) -> List[SnapshotMarker]:
    markers = []
    for index, line in enumerate(text.splitlines(), start=1):
        if "iii-parameter-snapshot:" not in line or ("//" not in line and "#" not in line):
            continue
        m = SNAPSHOT_MARKER_RE.search(line)
        if m:
            markers.append(SnapshotMarker(
                rel, index, m.group("parameter") or "", (m.group("reason") or "").strip()))
    return markers


def snapshot_marker_covers(marker: SnapshotMarker, line: int, lines: Sequence[str]) -> bool:
    """On the store's line, or in the comment lines directly above it."""
    if marker.line == line:
        return True
    if marker.line > line:
        return False
    return all(_comment_only(lines[index - 1]) for index in range(marker.line, line))


def check_snapshot_marker(marker: SnapshotMarker, matcher: "NameMatcher") -> Optional[str]:
    if not marker.parameter:
        return "snapshot marker names no parameter"
    if not marker.parameter.startswith("/") or not matcher.match(marker.parameter):
        return f"snapshot marker names {marker.parameter}, which is not a schema parameter"
    if not marker.reason:
        return f"snapshot marker for {marker.parameter} gives no reason"
    return None


def _callback_body(text: str, name: str, is_python: bool) -> Optional[Tuple[int, str]]:
    if is_python:
        try:
            tree = ast.parse(text)
        except SyntaxError:
            return None
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name:
                return node.lineno, ast.get_source_segment(text, node) or ""
        return None
    src = lex_cpp(Path("x"), "x", text)
    for mm in re.finditer(r"(?<![\w])" + re.escape(name) + r"\s*\(", src.masked):
        open_paren = mm.end() - 1
        close = _match_forward(src.masked, open_paren, "(", ")")
        after = src.masked[close + 1:close + 120]
        am = re.match(r"\s*(?:const\s*)?(?:noexcept\s*)?(?:override\s*)?(?:->\s*[\w:<>]+\s*)?\{", after)
        if am:
            brace = close + 1 + am.end() - 1
            end = _match_forward(src.masked, brace, "{", "}")
            return _line_of(text, mm.start()), src.code[brace:end + 1] + "".join(
                v for k, (e, v) in src.literals.items() if brace <= k <= end
            )
    return None


def check_marker(marker: Marker, package_files: Dict[str, str]) -> Optional[str]:
    callback = re.split(r"::|\.", marker.callback)[-1]
    definition = None
    for rel, text in package_files.items():
        found = _callback_body(text, callback, rel.endswith(".py"))
        if found is not None:
            definition = (rel, found[0], found[1])
            break
    if definition is None:
        return f"change callback '{marker.callback}' is not defined in the package"
    rel, def_line, body = definition
    parameter = marker.parameter
    leaf = re.escape(parameter.rsplit("/", 1)[-1])
    if parameter not in body and not re.search(r"[\"'][^\"'\n]*\b" + leaf + r"[\"']", body):
        return f"change callback '{marker.callback}' ({rel}:{def_line}) does not handle {parameter}"
    uses = 0
    for other_rel, text in package_files.items():
        for index, line in enumerate(text.splitlines(), start=1):
            if re.search(r"(?<![\w])" + re.escape(callback) + r"\b", line):
                if other_rel == rel and index == def_line:
                    continue
                if re.search(r"(?<![\w])" + re.escape(callback) + r"\s*\([^)]*\)\s*(?:const\s*)?(?:override\s*)?;", line):
                    continue  # a declaration
                uses += 1
    if uses == 0:
        return f"change callback '{marker.callback}' is never registered or called"
    return None


###############################################################################
# Workspace scan
###############################################################################


def discover_packages(workspace: Path) -> List[Path]:
    packages = []
    for pattern in PACKAGE_GLOBS:
        for path in sorted(workspace.glob(pattern)):
            if path.is_dir() and any(path.iterdir()):
                packages.append(path)
    return packages


def iter_source_files(package: Path) -> Iterable[Path]:
    for root, dirs, files in os.walk(package):
        root_path = Path(root)
        dirs[:] = [
            d for d in sorted(dirs)
            if d not in SKIPPED_DIRECTORY_NAMES
            and not d.startswith(".")
            and not d.endswith(".egg-info")
            and not (root_path / d / ".git").exists()
        ]
        for name in sorted(files):
            path = root_path / name
            if path.suffix not in CPP_SUFFIXES | PY_SUFFIXES:
                continue
            if re.search(r"(?:^test_|_test\.(?:cpp|cc|py)$|^conftest\.py$)", name):
                continue
            yield path


def scan_workspace(workspace: Path, schema_file: Path, packages: Optional[List[Path]] = None) -> ScanResult:
    schema = load_schema(schema_file)
    matcher = NameMatcher(schema)
    result = ScanResult()
    packages = packages if packages is not None else discover_packages(workspace)
    for package_dir in packages:
        package = package_dir.name
        cpp_sources: List[CppSource] = []
        py_files: Dict[str, str] = {}
        all_files: Dict[str, str] = {}
        for path in iter_source_files(package_dir):
            try:
                rel = path.relative_to(workspace).as_posix()
            except ValueError:
                rel = path.as_posix()
            pkg_rel = path.relative_to(package_dir.parent).as_posix()
            if any(pkg_rel.startswith(prefix) or pkg_rel == prefix for prefix in IMPLEMENTATION_FILES):
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            all_files[rel] = text
            result.files_scanned += 1
            if path.suffix in CPP_SUFFIXES:
                cpp_sources.append(lex_cpp(path, rel, text))
            else:
                py_files[rel] = text

        package_violations: List[Violation] = []
        if any("GetParameter" in src.text or "get_parameter" in src.text for src in cpp_sources):
            analyzer = CppPackageAnalyzer(package, cpp_sources, matcher)
            analyzer.prepare()
            analyzer.analyze()
            package_violations.extend(analyzer.violations)
            result.reads_found += analyzer.reads_found

        wrappers: Dict[str, Tuple[int, List[Optional[str]]]] = {}
        modules = []
        for rel, text in py_files.items():
            if "get_parameter" not in text:
                continue
            try:
                module = PyModuleAnalyzer(package, rel, text, matcher, {})
            except SyntaxError:
                continue
            wrappers.update(module.collect_wrappers())
            modules.append(module)
        for module in modules:
            module.wrappers = wrappers
            module.analyze()
            package_violations.extend(module.violations)
            result.reads_found += module.reads_found

        markers = [m for rel, text in all_files.items() for m in find_markers(rel, text)]
        snapshot_markers = [m for rel, text in all_files.items() for m in find_snapshot_markers(rel, text)]
        snapshot_problems = {(m.path, m.line): check_snapshot_marker(m, matcher) for m in snapshot_markers}
        file_lines = {rel: text.splitlines() for rel, text in all_files.items()}
        used_markers = set()
        used_snapshot_markers = set()
        seen = set()
        for violation in package_violations:
            dedupe = (violation.path, violation.line, violation.parameter, violation.target, violation.kind)
            if dedupe in seen:
                continue
            seen.add(dedupe)
            matches = matcher.match(violation.parameter) if not violation.parameter.startswith("?") else []
            if matches and all(entry.constant for entry in matches):
                result.allowed_constant.append(violation)
                continue
            snapshot = next(
                (
                    m for m in snapshot_markers
                    if m.path == violation.path
                    and m.parameter
                    and fnmatch.fnmatchcase(violation.parameter, m.parameter)
                    and snapshot_marker_covers(m, violation.line, file_lines.get(m.path, []))
                ),
                None,
            )
            if snapshot is not None:
                used_snapshot_markers.add((snapshot.path, snapshot.line))
                if snapshot_problems[(snapshot.path, snapshot.line)] is None:
                    violation.marker = f"snapshot {snapshot.parameter}: {snapshot.reason}"
                    result.allowed_snapshot.append(violation)
                    continue
            marker = next(
                (
                    m for m in markers
                    if m.path == violation.path
                    and m.line <= violation.line <= m.line + 4
                    and fnmatch.fnmatchcase(violation.parameter, m.parameter)
                ),
                None,
            )
            if marker is not None:
                used_markers.add((marker.path, marker.line))
                problem = check_marker(marker, all_files)
                if problem is None:
                    violation.marker = f"{marker.parameter} by {marker.callback}"
                    result.allowed_marker.append(violation)
                    continue
                result.marker_problems.append(MarkerProblem(marker.path, marker.line, problem))
            if not matches:
                result.unresolved.append(violation)
            result.violations.append(violation)
        for snapshot in snapshot_markers:
            problem = snapshot_problems[(snapshot.path, snapshot.line)]
            if problem is not None:
                result.marker_problems.append(MarkerProblem(snapshot.path, snapshot.line, problem))
            elif (snapshot.path, snapshot.line) not in used_snapshot_markers:
                result.marker_problems.append(MarkerProblem(
                    snapshot.path, snapshot.line,
                    f"snapshot marker for {snapshot.parameter} is not at or directly above "
                    "a stored read of it",
                ))
        for marker in markers:
            if (marker.path, marker.line) not in used_markers:
                result.marker_problems.append(MarkerProblem(
                    marker.path, marker.line,
                    f"marker for {marker.parameter} does not mark a stored read of it",
                ))
    result.violations.sort(key=lambda v: (v.package, v.path, v.line, v.parameter))
    return result


###############################################################################
# Declaration and read inventory (schema consistency)
###############################################################################
#
# The schema-consistency test (test_parameter_schema_consistency.py) needs every
# managed-parameter USE in code, not only the stored reads: each declaration
# (DeclareParameter/declare_parameter, DeclareParameters, ConfigurationEntry /
# configuration_entry_t views, entries added to an entry vector, brace pairs in
# a CreateConfiguration list, declaring helper wrappers) with its name and type,
# and each read (GetParameter(s), a managed get_parameter, read wrappers) with
# its name, whether or not the schema knows it. Names are resolved with the
# freshness scanner's resolver (literals, constants, concatenations, f-strings,
# name builders) and, in addition, range-for / for loops over literal lists are
# expanded. A part that cannot be resolved stays a wildcard; a name with no
# resolvable part is "?<expression>". Neither is ever passed silently: the test
# reports both as unresolved unless they are on its dynamic-name list.

CPP_PARAMETER_TYPES = {
    "PARAMETER_BOOL": "bool",
    "PARAMETER_INTEGER": "int",
    "PARAMETER_DOUBLE": "float",
    "PARAMETER_STRING": "string",
    "PARAMETER_BYTE_ARRAY": "byte_array",
    "PARAMETER_BOOL_ARRAY": "bool_array",
    "PARAMETER_INTEGER_ARRAY": "int_array",
    "PARAMETER_DOUBLE_ARRAY": "float_array",
    "PARAMETER_STRING_ARRAY": "string_array",
}
PY_PARAMETER_TYPES = {name[len("PARAMETER_"):]: value for name, value in CPP_PARAMETER_TYPES.items()}

CPP_ENTRY_TYPES = ("ConfigurationEntry", "configuration_entry_t")
PY_CONFIG_RECEIVER_RE = re.compile(r"config", flags=re.I)


@dataclass
class ParameterUse:
    """One declaration or read of a managed parameter in code."""

    package: str
    path: str  # relative to the workspace
    line: int
    kind: str  # "declare" (declares it on the node), "view" (a Configuration view entry), "read"
    expression: str  # the name expression as written
    names: List[str]  # resolved names; a "*" marks an unresolved part, "?expr" an unresolved name
    type: Optional[str] = None  # schema type spelling of the declared type (declare/view)
    type_expression: str = ""

    @property
    def resolved(self) -> bool:
        return bool(self.names) and all("*" not in n and not n.startswith("?") for n in self.names)

    def as_dict(self) -> dict:
        return {
            "package": self.package,
            "path": self.path,
            "line": self.line,
            "kind": self.kind,
            "expression": self.expression,
            "names": list(self.names),
            "type": self.type,
            "resolved": self.resolved,
        }


@dataclass
class Inventory:
    uses: List[ParameterUse] = field(default_factory=list)
    markers: List[Marker] = field(default_factory=list)
    files_scanned: int = 0

    def of_kind(self, *kinds: str) -> List[ParameterUse]:
        return [use for use in self.uses if use.kind in kinds]


def _product(choices: List[List[str]]) -> List[List[str]]:
    out: List[List[str]] = [[]]
    for options in choices:
        out = [prefix + [option] for prefix in out for option in options]
    return out


class CppInventory:
    """Declarations and reads of one package's C++ sources."""

    def __init__(self, analyzer: CppPackageAnalyzer):
        self.analyzer = analyzer
        self.package = analyzer.package
        self.uses: List[ParameterUse] = []
        self.entry_types: Set[str] = set(CPP_ENTRY_TYPES)
        # name -> (name argument index, name template, type argument index or None, fixed type expression)
        self.declare_wrappers: Dict[str, Tuple[int, List[Optional[str]], Optional[int], str]] = {}

    # -- Helpers ---------------------------------------------------------------

    def _args(self, src: CppSource, open_paren: int) -> Tuple[List[str], List[int], int]:
        """Top-level arguments of the call whose '(' is at open_paren, with start offsets."""
        close = _match_forward(src.masked, open_paren, "(", ")")
        return self._split_with_offsets(src, open_paren + 1, close) + (close,)

    def _split_with_offsets(self, src: CppSource, start: int, stop: int) -> Tuple[List[str], List[int]]:
        args, offsets = [], []
        depth = 0
        seg = start
        for index in range(start, stop):
            ch = src.masked[index]
            if ch in "([{":
                depth += 1
            elif ch in ")]}":
                depth -= 1
            elif ch == "," and depth == 0:
                args.append(src.code[seg:index])
                offsets.append(seg)
                seg = index + 1
        if src.code[seg:stop].strip():
            args.append(src.code[seg:stop])
            offsets.append(seg)
        return args, offsets

    def _literal_list(self, src: CppSource, brace: int) -> Optional[List[str]]:
        """The string literals of the braced list at brace, if it holds nothing else."""
        close = _match_forward(src.masked, brace, "{", "}")
        body = src.masked[brace + 1:close]
        if re.sub(r'"[^"\n]*"', "", body).replace(",", "").strip():
            return None
        values = [value for offset, (_, value) in sorted(src.literals.items()) if brace < offset < close]
        return values or None

    def _loop_values(self, src: CppSource, pos: int, ident: str) -> Optional[List[str]]:
        """Values of a range-for variable over a literal string list, if ident is one."""
        fn = self.analyzer._innermost_callable(self.analyzer.parsers[src.rel], pos)
        lower = fn.body[0] if fn is not None else 0
        while fn is not None and fn.parent is not None:
            fn = fn.parent
            lower = fn.body[0]
        head = src.masked[lower:pos]
        loops = list(re.finditer(
            r"\bfor\s*\(\s*(?:const\s+)?(?:auto|std::string(?:_view)?|const\s+char\s*\*|char\s+const\s*\*)\s*&{0,2}\s*"
            + re.escape(ident) + r"\s*:\s*",
            head,
        ))
        if not loops:
            return None
        after = lower + loops[-1].end()
        header_close = _match_forward(src.masked, lower + loops[-1].start() + head[loops[-1].start():].index("("), "(", ")")
        rest = src.masked[after:header_close]
        container = re.fullmatch(r"\s*([A-Za-z_]\w*)\s*", rest)
        if container is None:
            brace = rest.find("{")  # for (auto x : std::vector<std::string>{"a", "b"})
            return self._literal_list(src, after + brace) if brace >= 0 else None
        for scope_start in (lower, 0):
            text = src.masked[scope_start:pos]
            decls = list(re.finditer(r"(?<![\w.>])" + re.escape(container.group(1)) + r"\s*(?:=\s*)?\{", text))
            if decls:
                return self._literal_list(src, scope_start + decls[-1].end() - 1)
        return None

    def resolve(self, src: CppSource, pos: int, expr: str, slot_params: Sequence[str] = ()) -> Tuple[List[str], bool]:
        """Names an expression can produce; True when it contains a wrapper slot."""
        a = self.analyzer
        parts = a._resolve_parts(src, expr, slot_params)
        if parts is not None and any(part == "\0" for part in parts):
            return [], True
        if parts is not None and None in parts:
            pieces = [piece.strip() for piece in a._split_top(expr.strip(), "+")]
            bindings: Dict[str, List[List[str]]] = {}
            for piece in pieces:
                if re.fullmatch(r"[A-Za-z_]\w*", piece) and piece not in a.constants:
                    values = self._loop_values(src, pos, piece)
                    if values:
                        bindings[piece] = [[v] for v in values]
            if bindings:
                keys = sorted(bindings)
                names = []
                for combination in _product([bindings[k] for k in keys]):
                    bound = dict(zip(keys, combination))
                    resolved = a._resolve_parts(src, expr, slot_params, bound)
                    names.append(_wildcard_join(resolved or [None]) or f"?{expr.strip()}")
                return sorted(set(names)), False
        name = _wildcard_join(parts or [None])
        return [name or f"?{' '.join(expr.split())}"], False

    def type_of(self, src: CppSource, pos: int, expr: str) -> Optional[str]:
        m = re.search(r"\b(PARAMETER_[A-Z_]+)\b", expr)
        if m:
            return CPP_PARAMETER_TYPES.get(m.group(1))
        ident = re.fullmatch(r"\s*(?:[\w]+::)*([A-Za-z_]\w*)\s*", expr)
        if not ident:
            return None
        name = ident.group(1)
        hits = list(re.finditer(
            r"(?<![\w.>])" + re.escape(name) + r"\s*=\s*[\w:\s]*?\b(PARAMETER_[A-Z_]+)\b", src.masked[:pos]
        ))
        if hits:
            return CPP_PARAMETER_TYPES.get(hits[-1].group(1))
        return None

    def _add(self, src, pos, kind, expr, type_expr, slot_params=()) -> bool:
        names, slot = self.resolve(src, pos, expr, slot_params)
        if slot:
            return False
        type_ = self.type_of(src, pos, type_expr) if type_expr is not None else None
        self.uses.append(ParameterUse(
            self.package, src.rel, _line_of(src.text, pos), kind, " ".join(expr.split()), names, type_,
            " ".join((type_expr or "").split()),
        ))
        return True

    # -- Collection --------------------------------------------------------------

    def collect(self) -> None:
        a = self.analyzer
        for src in a.sources:
            for mm in re.finditer(r"\busing\s+([A-Za-z_]\w*)\s*=\s*(?:[\w]+::)*configuration_entry_t\s*;", src.masked):
                self.entry_types.add(mm.group(1))
        # Declaring wrappers first: a function whose DeclareParameter name is its own parameter.
        for src in a.sources:
            parser = a.parsers[src.rel]
            for mm in re.finditer(r"\bDeclareParameter\s*\(", src.masked):
                fn = a._innermost_callable(parser, mm.start())
                if fn is None or not fn.name or fn.is_lambda:
                    continue
                args, _, _ = self._args(src, mm.end() - 1)
                if len(args) != 2:
                    continue
                parts = a._resolve_parts(src, args[0], fn.params)
                if parts is None or "\0" not in parts:
                    continue
                slot = a._slot_param(args[0], fn.params)
                type_slot = a._slot_param(args[1], fn.params)
                self.declare_wrappers[fn.name] = (
                    fn.params.index(slot), parts,
                    fn.params.index(type_slot) if type_slot is not None else None, args[1],
                )
        for src in a.sources:
            self._collect_file(src)

    def _collect_file(self, src: CppSource) -> None:
        a = self.analyzer
        parser = a.parsers[src.rel]
        m = src.masked

        def params_at(pos):
            fn = a._innermost_callable(parser, pos)
            return fn.params if fn is not None and fn.name in self.declare_wrappers else ()

        for mm in re.finditer(r"\bDeclareParameter\s*\(", m):
            args, offsets, _ = self._args(src, mm.end() - 1)
            if len(args) != 2 or self._is_definition(src, mm.start()):
                continue
            self._add(src, offsets[0], "declare", args[0], args[1], params_at(mm.start()))
        for mm in re.finditer(r"\bDeclareParameters\s*\(", m):
            args, offsets, _ = self._args(src, mm.end() - 1)
            if len(args) != 2 or self._is_definition(src, mm.start()):
                continue
            names = self._brace_items(src, offsets[0], args[0])
            types = self._brace_items(src, offsets[1], args[1])
            if names is None or types is None or len(names) != len(types):
                self._add(src, offsets[0], "declare", args[0], None)
                continue
            for (name_expr, name_pos), (type_expr, _) in zip(names, types):
                self._add(src, name_pos, "declare", name_expr, type_expr)
        for name, (index, template, type_index, type_expr) in self.declare_wrappers.items():
            for mm in re.finditer(r"(?<![\w.>:])" + re.escape(name) + r"\s*\(", m):
                fn = a._innermost_callable(parser, mm.start())
                if fn is not None and fn.name == name or self._is_definition(src, mm.start()):
                    continue
                args, offsets, _ = self._args(src, mm.end() - 1)
                if index >= len(args):
                    continue
                arg_names, _ = self.resolve(src, offsets[index], args[index])
                names = []
                for arg_name in arg_names:
                    parts = [arg_name if part == "\0" else part for part in template]
                    names.append(_wildcard_join(parts) or f"?{args[index].strip()}")
                type_text = args[type_index] if type_index is not None and type_index < len(args) else type_expr
                self.uses.append(ParameterUse(
                    self.package, src.rel, _line_of(src.text, mm.start()), "declare",
                    " ".join(args[index].split()), names, self.type_of(src, offsets[index], type_text),
                    " ".join(type_text.split()),
                ))
        # Configuration view entries.
        ctor = r"(?<![\w.>])(?:[\w]+::)*(" + "|".join(re.escape(t) for t in sorted(self.entry_types)) + r")\s*\("
        for mm in re.finditer(ctor, m):
            args, offsets, _ = self._args(src, mm.end() - 1)
            if len(args) != 2:
                continue
            self._add(src, offsets[0], "view", args[0], args[1])
        vectors = set()
        vector_re = r"std::vector\s*<\s*(?:[\w]+::)*(?:" + "|".join(re.escape(t) for t in sorted(self.entry_types)) + r")\s*>\s*&?\s*([A-Za-z_]\w*)"
        for mm in re.finditer(vector_re, m):
            vectors.add(mm.group(1))
        for vector in sorted(vectors):
            for mm in re.finditer(r"(?<![\w.>])" + re.escape(vector) + r"\s*\.\s*emplace_back\s*\(", m):
                args, offsets, _ = self._args(src, mm.end() - 1)
                if len(args) == 2:
                    self._add(src, offsets[0], "view", args[0], args[1])
            # vector = { {name, type}, ... } or vector{...}
            for mm in re.finditer(r"(?<![\w.>])" + re.escape(vector) + r"\s*(?:=\s*)?\{", m):
                brace = mm.end() - 1
                close = _match_forward(m, brace, "{", "}")
                for item, item_pos in self._brace_items(src, brace, src.code[brace:close + 1]) or []:
                    self._brace_entry(src, item, item_pos)
        for mm in re.finditer(r"\bCreateConfiguration\s*\(", m):
            args, offsets, _ = self._args(src, mm.end() - 1)
            if len(args) != 2 or self._is_definition(src, mm.start()):
                continue
            for item, item_pos in self._brace_items(src, offsets[1], args[1]) or []:
                self._brace_entry(src, item, item_pos)
        # Reads.
        for pos, arg_start, arg_end in a._iter_raw_reads(src):
            fn = a._innermost_callable(parser, pos)
            params = fn.params if fn is not None and fn.name in a.wrappers else ()
            expr = src.code[arg_start:arg_end]
            if self._is_definition(src, pos) or not expr.strip():
                continue
            method = src.masked[pos:pos + 12].startswith("GetParameter")
            names, slot = self.resolve(src, arg_start, expr, params)
            if slot:
                continue  # inside a read wrapper: its callers are the reads
            if not method and not any(n.startswith("/") for n in names) and not re.search(
                r"config|params", a._receiver(src, pos), flags=re.I
            ):
                continue  # the node's own ROS parameter, not a managed one
            self.uses.append(ParameterUse(
                self.package, src.rel, _line_of(src.text, pos), "read", " ".join(expr.split()), names,
            ))
        for mm in re.finditer(r"\bGetParameters\s*\(", m):
            args, offsets, _ = self._args(src, mm.end() - 1)
            if len(args) != 1 or self._is_definition(src, mm.start()):
                continue
            for item, item_pos in self._brace_items(src, offsets[0], args[0]) or []:
                names, _ = self.resolve(src, item_pos, item)
                self.uses.append(ParameterUse(
                    self.package, src.rel, _line_of(src.text, item_pos), "read", " ".join(item.split()), names,
                ))
        for wrapper in a.wrappers.values():
            for mm in re.finditer(r"(?<![\w.>:])" + re.escape(wrapper.name) + r"\s*\(", m):
                fn = a._innermost_callable(parser, mm.start())
                if fn is not None and fn.name == wrapper.name or self._is_definition(src, mm.start()):
                    continue
                args, offsets, _ = self._args(src, mm.end() - 1)
                if wrapper.arg_index >= len(args):
                    continue
                arg_names, _ = self.resolve(src, offsets[wrapper.arg_index], args[wrapper.arg_index])
                names = []
                for arg_name in arg_names:
                    parts = [arg_name if part == "\0" else part for part in wrapper.template]
                    names.append(_wildcard_join(parts) or f"?{args[wrapper.arg_index].strip()}")
                self.uses.append(ParameterUse(
                    self.package, src.rel, _line_of(src.text, mm.start()), "read",
                    " ".join(args[wrapper.arg_index].split()), names,
                ))

    def _brace_entry(self, src: CppSource, item: str, item_pos: int) -> None:
        text = item.strip()
        if not text.startswith("{"):
            return  # a constructor call: collected as such
        inner = self._brace_items(src, item_pos, text)
        if inner is not None and len(inner) == 2:
            self._add(src, inner[0][1], "view", inner[0][0], inner[1][0])

    def _brace_items(self, src: CppSource, pos: int, text: str) -> Optional[List[Tuple[str, int]]]:
        """Elements of a braced list text starting at pos ('{a, b}'), with their offsets."""
        lead = len(text) - len(text.lstrip())
        start = pos + lead
        if start >= len(src.masked) or src.masked[start] != "{":
            return None
        close = _match_forward(src.masked, start, "{", "}")
        args, offsets = self._split_with_offsets(src, start + 1, close)
        return [(arg, offset + (len(arg) - len(arg.lstrip()))) for arg, offset in zip(args, offsets) if arg.strip()]

    _NOT_A_TYPE = {"return", "else", "new", "throw", "co_return", "case", "co_await", "co_yield", "delete", "do"}

    def _is_definition(self, src: CppSource, pos: int) -> bool:
        """True when the name at pos is declared or defined there (`void X::Name(`), not called."""
        m = src.masked
        i = pos
        while True:  # skip qualifiers (`Configurator<nodeT>::`, `detail::`)
            j = _skip_ws_back(m, i - 1)
            if j < 1 or m[j - 1:j + 1] != "::":
                break
            k = _skip_ws_back(m, j - 2)
            if k >= 0 and m[k] == ">":
                k = _skip_ws_back(m, _match_backward(m, k, "<", ">") - 1)
            while k >= 0 and (m[k].isalnum() or m[k] == "_"):
                k -= 1
            i = k + 1
        j = _skip_ws_back(m, i - 1)
        if j < 0:
            return False
        if m[max(0, j - 1):j + 1] == "->":
            return False
        if m[j] in "&*>":
            return True
        if m[j].isalnum() or m[j] == "_":
            word = re.search(r"[A-Za-z_]\w*$", m[:j + 1]).group(0)
            return word not in self._NOT_A_TYPE
        return False


class PyInventory:
    """Declarations and reads of one Python module."""

    def __init__(self, module: PyModuleAnalyzer):
        self.module = module
        self.uses: List[ParameterUse] = []

    def _loop_values(self, node: ast.AST, ident: str) -> Optional[List[str]]:
        current = self.module.parents.get(node)
        while current is not None:
            generators = []
            if isinstance(current, (ast.For, ast.AsyncFor)):
                generators = [(current.target, current.iter)]
            elif isinstance(current, (ast.ListComp, ast.SetComp, ast.GeneratorExp, ast.DictComp)):
                generators = [(g.target, g.iter) for g in current.generators]
            for target, iterable in generators:
                if isinstance(target, ast.Name) and target.id == ident and isinstance(iterable, (ast.Tuple, ast.List, ast.Set)):
                    values = [e.value for e in iterable.elts if isinstance(e, ast.Constant) and isinstance(e.value, str)]
                    if len(values) == len(iterable.elts):
                        return values
            current = self.module.parents.get(current)
        return None

    def resolve(self, node: ast.AST, slot_params: Sequence[str] = ()) -> Tuple[List[str], bool]:
        parts = self.module.resolve_parts(node, slot_params)
        if "\0" in parts:
            return [], True
        if None in parts:
            names = {n.id for n in ast.walk(node) if isinstance(n, ast.Name)}
            bindings = {ident: self._loop_values(node, ident) for ident in sorted(names)}
            bindings = {k: v for k, v in bindings.items() if v}
            if bindings:
                saved = dict(self.module.constants)
                out = []
                try:
                    keys = sorted(bindings)
                    for combination in _product([bindings[k] for k in keys]):
                        self.module.constants.update(dict(zip(keys, combination)))
                        out.append(_wildcard_join(self.module.resolve_parts(node, slot_params)) or f"?{ast.unparse(node)}")
                finally:
                    self.module.constants = saved
                return sorted(set(out)), False
        name = _wildcard_join(parts)
        return [name or f"?{ast.unparse(node)}"], False

    @staticmethod
    def type_of(node: Optional[ast.AST]) -> Optional[str]:
        if node is None:
            return None
        if isinstance(node, ast.Constant) and not isinstance(node.value, (bytes, type(None))):
            # A plain ROS parameter declared with its default value.
            return {bool: "bool", int: "int", float: "float", str: "string"}.get(type(node.value))
        text = ast.unparse(node)
        m = re.search(r"(?:Type\.|\b)(BOOL|INTEGER|DOUBLE|STRING|BYTE_ARRAY|BOOL_ARRAY|INTEGER_ARRAY|DOUBLE_ARRAY|STRING_ARRAY)\b", text)
        return PY_PARAMETER_TYPES.get(m.group(1)) if m else None

    def _add(self, call: ast.AST, kind: str, name_node: ast.AST, type_node: Optional[ast.AST], slot_params=()) -> None:
        names, slot = self.resolve(name_node, slot_params)
        if slot:
            return
        self.uses.append(ParameterUse(
            self.module.package, self.module.rel, call.lineno, kind, ast.unparse(name_node), names,
            self.type_of(type_node), ast.unparse(type_node) if type_node is not None else "",
        ))

    def collect(self) -> None:
        mod = self.module
        for call in ast.walk(mod.tree):
            if not isinstance(call, ast.Call):
                continue
            func = call.func
            callee = _py_callee(call)
            receiver = ast.unparse(func.value) if isinstance(func, ast.Attribute) else ""
            fn_params = self._enclosing_params(call)
            if callee == "ConfigurationEntry":
                name = call.args[0] if call.args else next((k.value for k in call.keywords if k.arg == "full_name"), None)
                type_ = call.args[1] if len(call.args) > 1 else next((k.value for k in call.keywords if k.arg == "parameter_type"), None)
                if name is not None:
                    self._add(call, "view", name, type_)
                continue
            if callee == "declare_parameter" and PY_CONFIG_RECEIVER_RE.search(receiver) and call.args:
                self._add(call, "declare", call.args[0], call.args[1] if len(call.args) > 1 else None, fn_params)
                continue
            if callee == "declare_parameter" and isinstance(func, ast.Attribute) and call.args:
                # A plain ROS parameter with an absolute (managed) name, declared
                # with its default value (the charger/gripper driver).
                names, slot = self.resolve(call.args[0], fn_params)
                if not slot and any(n.startswith("/") for n in names):
                    self._add(call, "declare", call.args[0], call.args[1] if len(call.args) > 1 else None, fn_params)
                    continue
            if callee == "declare_parameters" and PY_CONFIG_RECEIVER_RE.search(receiver) and len(call.args) >= 2:
                names, types = call.args[0], call.args[1]
                if isinstance(names, (ast.List, ast.Tuple)) and isinstance(types, (ast.List, ast.Tuple)) and len(names.elts) == len(types.elts):
                    for name, type_ in zip(names.elts, types.elts):
                        self._add(call, "declare", name, type_)
                else:
                    self._add(call, "declare", names, None)
                continue
            if callee in READ_METHODS_PY and isinstance(func, ast.Attribute) and call.args:
                names, slot = self.resolve(call.args[0], fn_params)
                if slot:
                    continue
                if not PY_CONFIG_RECEIVER_RE.search(receiver) and not any(n.startswith("/") for n in names):
                    continue  # the node's own ROS parameter
                self.uses.append(ParameterUse(mod.package, mod.rel, call.lineno, "read", ast.unparse(call.args[0]), names))
                continue
            if callee == "get_parameters" and isinstance(func, ast.Attribute) and PY_CONFIG_RECEIVER_RE.search(receiver) and call.args:
                names_node = call.args[0]
                for element in (names_node.elts if isinstance(names_node, (ast.List, ast.Tuple)) else [names_node]):
                    names, _ = self.resolve(element, fn_params)
                    self.uses.append(ParameterUse(mod.package, mod.rel, call.lineno, "read", ast.unparse(element), names))
                continue
            if callee in mod.wrappers and not (isinstance(func, ast.Attribute) and callee in READ_METHODS_PY):
                index, template = mod.wrappers[callee]
                if index < len(call.args):
                    arg_names, _ = self.resolve(call.args[index])
                    names = []
                    for arg_name in arg_names:
                        parts = [arg_name if part == "\0" else part for part in template]
                        names.append(_wildcard_join(parts) or f"?{ast.unparse(call.args[index])}")
                    self.uses.append(ParameterUse(mod.package, mod.rel, call.lineno, "read", ast.unparse(call.args[index]), names))

    def _enclosing_params(self, node: ast.AST) -> List[str]:
        current = self.module.parents.get(node)
        while current is not None:
            if isinstance(current, (ast.FunctionDef, ast.AsyncFunctionDef)):
                if current.name in self.module.wrappers:
                    return [a.arg for a in current.args.args]
                return []
            current = self.module.parents.get(current)
        return []


def inventory_workspace(workspace: Path, schema_file: Path, packages: Optional[List[Path]] = None) -> Inventory:
    """Every managed-parameter declaration and read in the workspace's III packages."""
    matcher = NameMatcher(load_schema(schema_file))
    inventory = Inventory()
    packages = packages if packages is not None else discover_packages(workspace)
    for package_dir in packages:
        package = package_dir.name
        cpp_sources: List[CppSource] = []
        py_files: Dict[str, str] = {}
        for path in iter_source_files(package_dir):
            try:
                rel = path.relative_to(workspace).as_posix()
            except ValueError:
                rel = path.as_posix()
            pkg_rel = path.relative_to(package_dir.parent).as_posix()
            if any(pkg_rel.startswith(prefix) or pkg_rel == prefix for prefix in IMPLEMENTATION_FILES):
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            inventory.files_scanned += 1
            inventory.markers.extend(find_markers(rel, text))
            if path.suffix in CPP_SUFFIXES:
                cpp_sources.append(lex_cpp(path, rel, text))
            else:
                py_files[rel] = text
        if any(re.search(r"GetParameter|get_parameter|DeclareParameter|configuration_entry_t|ConfigurationEntry", src.text)
               for src in cpp_sources):
            analyzer = CppPackageAnalyzer(package, cpp_sources, matcher)
            analyzer.prepare()
            cpp = CppInventory(analyzer)
            cpp.collect()
            inventory.uses.extend(cpp.uses)
        wrappers: Dict[str, Tuple[int, List[Optional[str]]]] = {}
        modules = []
        for rel, text in py_files.items():
            if not re.search(r"get_parameter|declare_parameter|ConfigurationEntry", text):
                continue
            try:
                module = PyModuleAnalyzer(package, rel, text, matcher, {})
            except SyntaxError:
                continue
            wrappers.update(module.collect_wrappers())
            modules.append(module)
        for module in modules:
            module.wrappers = wrappers
            py = PyInventory(module)
            py.collect()
            inventory.uses.extend(py.uses)
    inventory.uses.sort(key=lambda u: (u.path, u.line, u.kind, tuple(u.names)))
    return inventory


###############################################################################
# CLI
###############################################################################


def default_workspace() -> Path:
    env = os.environ.get("III_PARAMETER_FRESHNESS_WORKSPACE")
    if env:
        return Path(env)
    return Path(__file__).resolve().parents[3]


def default_schema() -> Path:
    return Path(__file__).resolve().parents[1] / "config" / "parameters" / "parameter_manifest.yaml"


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--workspace", type=Path, default=default_workspace())
    parser.add_argument("--schema", type=Path, default=default_schema())
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--keys", action="store_true", help="print the known-violation keys")
    parser.add_argument(
        "--inventory", action="store_true",
        help="print every managed-parameter declaration and read (schema consistency) as JSON",
    )
    args = parser.parse_args(argv)
    if args.inventory:
        inventory = inventory_workspace(args.workspace, args.schema)
        print(json.dumps({
            "files_scanned": inventory.files_scanned,
            "uses": [use.as_dict() for use in inventory.uses],
        }, indent=2))
        return 0
    result = scan_workspace(args.workspace, args.schema)
    if args.json:
        print(json.dumps({
            "violations": [v.as_dict() for v in result.violations],
            "allowed_constant": [v.as_dict() for v in result.allowed_constant],
            "allowed_marker": [v.as_dict() for v in result.allowed_marker],
            "allowed_snapshot": [dict(v.as_dict(), marker=v.marker) for v in result.allowed_snapshot],
            "marker_problems": [vars(p) for p in result.marker_problems],
            "files_scanned": result.files_scanned,
            "reads_found": result.reads_found,
        }, indent=2))
        return 0
    if args.keys:
        for key in sorted({v.key for v in result.violations}):
            print(f'    "{key}",')
        return 0
    print(f"files scanned: {result.files_scanned}, reads found: {result.reads_found}")
    print(f"stored constant reads (allowed): {len(result.allowed_constant)}")
    print(f"stored reads with a valid marker (allowed): {len(result.allowed_marker)}")
    print(f"per-event snapshots with a valid marker (allowed): {len(result.allowed_snapshot)}")
    print(f"stored runtime-editable reads: {len(result.violations)}")
    for v in result.violations:
        print(f"  {v.path}:{v.line}  {v.parameter}  [{v.kind} -> {v.target}]  read at line {v.read_line}  {v.detail}")
    for problem in result.marker_problems:
        print(f"  MARKER {problem.path}:{problem.line}: {problem.message}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
