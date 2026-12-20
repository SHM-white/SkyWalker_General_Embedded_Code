#!/usr/bin/env python3
"""Index C/C++ header declarations (types, functions, members) for the browser.

This is a lightweight, dependency-free scanner, not a compiler front end. It
reads declarations from headers, keeps source line numbers for deep links, and
attaches the nearest documentation comment as a one-line brief.
"""

import os
from pathlib import Path
import re

HEADER_SUFFIXES = {".h", ".hpp", ".hh", ".hxx"}
SKIP_DIRS = {
    "node_modules", "build", "dist", "_site", "target", "vendor", "__pycache__",
    "venv", "env", "coverage", "htmlcov", "tests",
}
SPECIFIERS = ("static", "virtual", "inline", "constexpr", "explicit", "friend", "extern", "consteval")
TYPE_KINDS = ("class", "struct", "union", "enum", "typedef")
SKIP_START = re.compile(r"^(?:using\s+namespace|friend\b|static_assert|return\b|goto\b|delete\b|public\b|private\b|protected\b)")
FORWARD = re.compile(r"^(?:class|struct|union|enum(?:\s+(?:class|struct))?)\s+[\w:]+(?:\s*:\s*[\w:\s]+)?$")
IDENT_TAIL = re.compile(r"([A-Za-z_]\w*)\s*(?:\[[^\]]*\]\s*)*$")
DOC_NOISE = re.compile(r"copyright|spdx|license|generated|^[-=*_/\s]+$", re.I)


def norm(text):
    return re.sub(r"\s+", " ", text).strip()


def tidy(text):
    text = norm(text)
    text = re.sub(r"\(\s+", "(", text)
    text = re.sub(r"\s+\)", ")", text)
    return re.sub(r"\s+,", ",", text)


def strip_attributes(text):
    text = re.sub(r"\[\[.*?\]\]", " ", text)
    text = re.sub(r"__attribute__\s*\(\(.*?\)\)", " ", text)
    text = re.sub(r"\balignas\s*\([^)]*\)", " ", text)
    return norm(text)


def split_template(text):
    """Return (template prefix, remainder)."""
    match = re.match(r"template\s*<", text)
    if not match:
        return "", text
    depth, i = 1, match.end()
    while i < len(text) and depth:
        depth += {"<": 1, ">": -1}.get(text[i], 0)
        i += 1
    return norm(text[:i]), text[i:].strip()


def match_paren(text, open_index):
    depth = 0
    for i in range(open_index, len(text)):
        if text[i] == "(":
            depth += 1
        elif text[i] == ")":
            depth -= 1
            if depth == 0:
                return i
    return len(text) - 1


def clean_comment(body):
    lines = []
    for raw in body.splitlines():
        line = raw.strip()
        line = re.sub(r"^/\*+!?<?|\*+/$|^//[/!]?<?|^\*+(?!/)", "", line).strip()
        line = re.sub(r"\*+/\s*$", "", line).strip()
        lines.append(line)
    return norm(" ".join(lines))


def brief_of(text):
    if not text or DOC_NOISE.search(text):
        return ""
    text = re.sub(r"[@\\]brief\s*", "", text)
    text = re.split(r"[@\\](?:param|return|retval|note|warning|details)\b", text)[0].strip()
    match = re.search(r"[。！？]|[.!?](?=\s|$)", text)
    if match:
        text = text[:match.end()]
    return (text[:177] + "…") if len(text) > 180 else text


class Scope:
    __slots__ = ("kind", "names", "obj", "access", "typedef")

    def __init__(self, kind, names=(), obj=None, access="pub", typedef=False):
        self.kind, self.names, self.obj, self.access, self.typedef = kind, list(names), obj, access, typedef


class Parser:
    def __init__(self, text, file_index, out):
        self.text = text.replace("\r\n", "\n")
        self.file = file_index
        self.out = out
        self.line = 1
        self.scopes = [Scope("file")]
        self.stmt = []
        self.has_text = False
        self.stmt_line = 0
        self.decl_doc = ""
        self.paren = 0
        self.skip_depth = 0
        self.after_skip = None
        self.doc = None  # [text, first_line, last_line]
        self.last = None  # (symbol, line)
        self.pending = None
        self.pending_typedef = False

    # ---- context helpers
    @property
    def scope(self):
        return self.scopes[-1]

    def namespace(self):
        return "::".join(name for scope in self.scopes if scope.kind == "ns" for name in scope.names)

    def container(self):
        for scope in reversed(self.scopes):
            if scope.kind == "class":
                return scope.obj
            if scope.kind in ("ns", "anon", "file"):
                return None
        return None

    def in_anonymous(self):
        return any(scope.kind == "anon" for scope in self.scopes) or any(
            scope.kind == "class" and scope.obj.get("_drop") for scope in self.scopes)

    def access(self):
        scope = self.scope
        return scope.access if scope.kind == "class" else "pub"

    # ---- statement buffer
    def push(self, char):
        if char.isspace():
            if self.has_text and self.stmt and self.stmt[-1] != " ":
                self.stmt.append(" ")
            return
        if not self.has_text:
            self.has_text = True
            self.stmt_line = self.line
            doc = self.doc
            self.decl_doc = doc[0] if doc and self.line - doc[2] <= 1 else ""
            self.doc = None
        self.stmt.append(char)

    def clear(self):
        self.stmt = []
        self.has_text = False
        self.paren = 0

    def text_of(self):
        return tidy("".join(self.stmt))

    # ---- symbols
    def add(self, **fields):
        fields["f"] = self.file
        fields["l"] = fields.pop("line", self.stmt_line)
        fields.setdefault("b", brief_of(self.decl_doc))
        fields["ns"] = self.namespace()
        fields["_cont"] = self.container()
        fields["a"] = self.access()
        fields["_drop"] = self.in_anonymous()
        self.out.append(fields)
        self.last = (fields, self.line)
        return fields

    def comment(self, body, first, last):
        if self.skip_depth or self.has_text:
            return
        if self.last and self.last[1] == first and not self.last[0].get("b"):
            self.last[0]["b"] = brief_of(clean_comment(body))
            return
        cleaned = clean_comment(body)
        if not cleaned:
            return
        if self.doc and first - self.doc[2] <= 1:
            self.doc[0] = norm(self.doc[0] + " " + cleaned)
            self.doc[2] = last
        else:
            self.doc = [cleaned, first, last]

    def macro(self, directive, first_line):
        match = re.match(r"#\s*define\s+([A-Za-z_]\w*)(\([^)]*\))?", directive)
        if not match:
            return
        name = match.group(1)
        if re.search(r"_(?:H|HPP|HXX|H_|HPP_)$", name) or name.startswith("_"):
            return
        doc = self.doc
        text = doc[0] if doc and first_line - doc[2] <= 1 else ""
        self.doc = None
        self.out.append({
            "k": "macro", "n": name, "p": match.group(2) or "", "f": self.file, "l": first_line,
            "b": brief_of(text), "ns": "", "_cont": None, "a": "pub", "_drop": False,
        })

    # ---- scanning
    def run(self):
        text, n = self.text, len(self.text)
        i, line_start = 0, True
        while i < n:
            c = text[i]
            if c == "\n":
                self.line += 1
                line_start = True
                self.push(" ")
                i += 1
                continue
            if c in " \t":
                self.push(" ")
                i += 1
                continue
            if c == "/" and text.startswith("//", i):
                j = text.find("\n", i)
                j = n if j < 0 else j
                self.comment(text[i:j], self.line, self.line)
                i = j
                continue
            if c == "/" and text.startswith("/*", i):
                j = text.find("*/", i + 2)
                j = n if j < 0 else j + 2
                body = text[i:j]
                last = self.line + body.count("\n")
                self.comment(body, self.line, last)
                self.line = last
                self.push(" ")
                i = j
                continue
            if c == "#" and line_start and not self.has_text:
                j = i
                while True:
                    e = text.find("\n", j)
                    if e < 0:
                        e = n
                        break
                    if text[e - 1] == "\\":
                        j = e + 1
                        continue
                    break
                directive = text[i:e]
                if not self.skip_depth:
                    self.macro(directive.replace("\\\n", " "), self.line)
                self.line += directive.count("\n")
                i = e
                continue
            line_start = False
            if c in "\"'":
                j = i + 1
                while j < n and text[j] != c and text[j] != "\n":
                    j += 2 if text[j] == "\\" else 1
                literal = text[i:j + 1]
                if not self.skip_depth:
                    for ch in literal:
                        self.push(ch)
                i = j + 1
                continue
            if self.skip_depth:
                if c == "{":
                    self.skip_depth += 1
                elif c == "}":
                    self.skip_depth -= 1
                    if not self.skip_depth:
                        self.skip_done()
                i += 1
                continue
            if c == "(":
                self.paren += 1
            elif c == ")":
                self.paren = max(0, self.paren - 1)
            elif self.paren == 0:
                if c == "{":
                    self.open_brace()
                    i += 1
                    continue
                if c == "}":
                    self.close_brace()
                    i += 1
                    continue
                if c == ";":
                    self.semicolon()
                    i += 1
                    continue
                if c == ",":
                    if self.scope.kind == "enum":
                        self.enumerator()
                        i += 1
                        continue
                elif c == ":":
                    if text.startswith("::", i):
                        self.push(":")
                        self.push(":")
                        i += 2
                        continue
                    word = "".join(self.stmt).strip()
                    if word in ("public", "private", "protected") and self.scope.kind == "class":
                        self.scope.access = {"public": "pub", "protected": "pro", "private": "pri"}[word]
                        self.clear()
                        i += 1
                        continue
            self.push(c)
            i += 1

    def skip_done(self):
        if self.after_skip == "init":
            for ch in " {}":
                self.push(ch)
        else:
            self.clear()
        self.after_skip = None

    # ---- scope transitions
    def open_brace(self):
        self.pending = None
        text = self.text_of()
        kind = self.scope.kind
        if kind == "enum" or not text:
            self.start_skip("init" if text else None)
            return
        template, rest = split_template(strip_attributes(text))
        match = re.match(r"^(?:inline\s+)?namespace(?:\s+([\w:]+))?$", rest)
        if match:
            names = match.group(1).split("::") if match.group(1) else []
            self.scopes.append(Scope("ns", names) if names else Scope("anon"))
            self.clear()
            return
        if re.match(r'^extern\s+"[^"]*"$', rest):
            self.scopes.append(Scope("transparent"))
            self.clear()
            return
        typedef = rest.startswith("typedef ")
        body = rest[8:].strip() if typedef else rest
        match = re.match(r"^enum(?:\s+(class|struct))?(?:\s+([A-Za-z_]\w*))?(?:\s*:\s*([\w:\s]+?))?$", body)
        if match:
            name = match.group(2)
            obj = self.add(k="enum", n=name, e=[], line=self.stmt_line,
                           bs=match.group(3) or "", fl=["scoped"] if match.group(1) else [])
            if not name and not typedef:
                obj["_drop"] = True
            self.scopes.append(Scope("enum", obj=obj, typedef=typedef))
            self.clear()
            return
        match = re.match(r"^(class|struct|union)\b\s*(?:(?:__\w+|[A-Z][A-Z0-9_]*)\s+(?=(?!final\b)[A-Za-z_]))*([A-Za-z_]\w*(?:\s*<[^{}]*>)?)?\s*(?:final\s*)?(?::\s*(.*))?$", body)
        if match and "(" not in body.split(match.group(1))[0]:
            name = match.group(2)
            if name in ("final",):
                name = None
            obj = self.add(k=match.group(1), n=name, tp=template, bs=tidy(match.group(3) or ""), line=self.stmt_line)
            if not name and not typedef:
                obj["_drop"] = True
            self.scopes.append(Scope("class", obj=obj, typedef=typedef,
                                     access="pri" if match.group(1) == "class" else "pub"))
            self.clear()
            return
        if "(" in rest and self.scope.kind != "enum":
            self.function(rest, template)
            self.start_skip("func")
            return
        self.start_skip("init")

    def start_skip(self, mode):
        self.after_skip = mode
        self.skip_depth = 1
        if mode is None:
            self.clear()

    def close_brace(self):
        self.pending = None
        self.doc = None
        scope = self.scope
        if scope.kind == "file":
            self.clear()
            return
        if scope.kind == "enum":
            self.enumerator()
        self.scopes.pop()
        if scope.kind in ("enum", "class"):
            self.pending, self.pending_typedef = scope.obj, scope.typedef
        self.clear()

    def enumerator(self):
        text = self.text_of()
        self.clear()
        if text:
            self.scope.obj["e"].append(text)

    def semicolon(self):
        text = self.text_of()
        line = self.stmt_line
        if self.pending is not None:
            obj, self.pending = self.pending, None
            if not obj.get("n") and self.pending_typedef and text:
                match = IDENT_TAIL.search(text.split(",")[0].replace("*", " "))
                if match:
                    obj["n"] = match.group(1)
                    obj["_drop"] = obj["_drop"] and False
            self.clear()
            return
        self.clear()
        if not text or self.scope.kind in ("enum", "file") and not text:
            return
        if self.scope.kind == "enum":
            return
        if SKIP_START.match(text) or FORWARD.match(strip_attributes(text)):
            return
        self.stmt_line = line
        self.declaration(text)

    # ---- declarations
    def declaration(self, text):
        template, rest = split_template(strip_attributes(text))
        match = re.match(r"^using\s+([A-Za-z_]\w*)\s*=\s*(.+)$", rest)
        if match:
            self.add(k="typedef", n=match.group(1), r=match.group(2), tp=template)
            return
        if rest.startswith("using "):
            return
        if rest.startswith("typedef "):
            self.typedef(rest[8:].strip())
            return
        found = self.find_function(rest)
        if found:
            self.function(rest, template, found)
        else:
            self.variable(rest)

    def typedef(self, body):
        match = re.search(r"\(\s*[*&^]\s*([A-Za-z_]\w*)\s*\)", body)
        if match:
            self.add(k="typedef", n=match.group(1), r=norm(body.replace(match.group(1), "", 1)))
            return
        match = IDENT_TAIL.search(body)
        if match:
            self.add(k="typedef", n=match.group(1), r=norm(body[:match.start()]))

    def find_function(self, text):
        match = re.search(r"\boperator\s*(?:\(\s*\)|\[\s*\]|new\b|delete\b|[^\s(\w]+|\s+[\w:]+(?:\s*[*&]+)?)\s*\(", text)
        if match:
            return norm(text[match.start():match.end() - 1]), match.start(), match.end() - 1
        open_index = text.find("(")
        if open_index < 0 or re.match(r"\(\s*[*&^]", text[open_index:]):
            return None
        match = re.search(r"(~?[A-Za-z_]\w*(?:::~?[A-Za-z_]\w*)*)\s*$", text[:open_index])
        if not match or match.group(1) in ("decltype", "sizeof", "alignas"):
            return None
        return match.group(1), match.start(), open_index

    def function(self, text, template, found=None):
        found = found or self.find_function(text)
        if not found:
            return
        name, start, open_index = found
        close_index = match_paren(text, open_index)
        returns = text[:start].strip()
        params = text[open_index:close_index + 1]
        tail = text[close_index + 1:].strip()
        colon = re.search(r"(?<!:):(?!:)", tail)
        if colon:
            tail = tail[:colon.start()].strip()
        container = self.container() if self.scope.kind == "class" else None
        simple = name.split("::")[-1]
        constructor = container is not None and simple.lstrip("~") == (container.get("n") or "").split("<")[0]
        if not returns and not constructor:
            return
        if re.fullmatch(r"[A-Z][A-Z0-9_]{3,}", simple):
            return
        flags = [word for word in SPECIFIERS if re.search(rf"\b{word}\b", returns)]
        for word in ("const", "noexcept", "override", "final"):
            if re.search(rf"\b{word}\b", tail):
                flags.append(word)
        if re.search(r"=\s*0\b", tail):
            flags.append("pure")
        if re.search(r"=\s*delete\b", tail):
            flags.append("deleted")
        if re.search(r"=\s*default\b", tail):
            flags.append("defaulted")
        for word in SPECIFIERS:
            returns = re.sub(rf"\b{word}\b", "", returns)
        if len(params) > 260:
            params = params[:259] + "…)"
        kind = "function"
        if container is not None:
            kind = "dtor" if simple.startswith("~") else "ctor" if constructor else "method"
        self.add(k=kind, n=name, r=norm(returns), p=tidy(params), t=norm(re.sub(r"=\s*(?:0|default|delete)\b", "", tail))[:90],
                 tp=template, fl=flags)

    def variable(self, text):
        parts, depth, start = [], 0, 0
        for index, char in enumerate(text):
            if char in "([{<":
                depth += 1
            elif char in ")]}>":
                depth -= 1
            elif char == "," and depth == 0:
                parts.append(text[start:index])
                start = index + 1
        parts.append(text[start:])
        returns, flags = "", []
        for number, part in enumerate(parts):
            cut, depth = len(part), 0
            for index, char in enumerate(part):
                if char in "([{":
                    depth += 1
                elif char in ")]}":
                    depth -= 1
                elif char == "=" and depth == 0:
                    cut = index
                    break
            decl = re.sub(r"\s*:\s*\d+\s*$", "", part[:cut].strip())
            match = IDENT_TAIL.search(decl)
            if not match:
                return
            if number == 0:
                returns = norm(decl[:match.start()])
                if not returns:
                    return
                flags = [word for word in ("static", "constexpr", "const", "inline", "extern", "volatile") if re.search(rf"\b{word}\b", returns)]
                kind_type = returns
            else:
                kind_type = re.sub(r"[\w\s]*$", "", decl[:match.start()]).strip()
                kind_type = norm(re.sub(r"^[\w:<>\s]*?(?=[*&]*\s*$)", "", decl[:match.start()])) if False else returns.rstrip("*& ") + (" " + decl[:match.start()].strip() if decl[:match.start()].strip() else "")
            value = norm(part[cut + 1:]) if cut < len(part) else ""
            self.add(k="field" if self.scope.kind == "class" else "var", n=match.group(1), r=kind_type if number else returns,
                     v=value[:60], fl=flags)


def finalize(raw):
    result = []
    for sym in raw:
        cont = sym.pop("_cont", None)
        drop = sym.pop("_drop", False)
        name = sym.get("n")
        if drop or not name or (cont is not None and (cont.get("_gone") or not cont.get("n"))):
            sym["_gone"] = True
            continue
        base = (cont["q"] + "::") if cont else (sym["ns"] + "::" if sym["ns"] else "")
        sym["q"] = base + name
        sym["c"] = cont["q"] if cont else ""
        result.append(sym)
    return result


def scan_symbols(root, documents=()):
    """Return {files, namespaces, symbols}. `documents` is [(path, text)] used for cross-links."""
    root = Path(root)
    files, raw = [], []
    for directory, folders, names in os.walk(root, followlinks=False):
        folders[:] = sorted(name for name in folders if not (
            name.startswith(".") or name in SKIP_DIRS or name.startswith("build-")
            or (Path(directory) / name).is_symlink()))
        for name in sorted(names):
            path = Path(directory) / name
            if path.suffix.lower() not in HEADER_SUFFIXES or path.is_symlink():
                continue
            relative = path.relative_to(root).as_posix()
            try:
                text = path.read_text(encoding="utf-8-sig", errors="replace")
            except OSError:
                continue
            index = len(files)
            files.append(relative)
            Parser(text, index, raw).run()
    symbols = finalize(raw)
    namespaces = sorted({sym["ns"] for sym in symbols})
    ns_index = {value: i for i, value in enumerate(namespaces)}
    link_documents(symbols, documents)
    for sym in symbols:
        sym["ns"] = ns_index[sym["ns"]]
        for key in [key for key, value in sym.items() if value in ("", [], None) and key not in ("n", "q")]:
            del sym[key]
    return {"files": files, "namespaces": namespaces, "symbols": symbols}


def link_documents(symbols, documents):
    """Attach up to six Markdown pages that mention a type, free function or macro."""
    weight = lambda path: (0 if path.startswith("docs/api/") else 1 if path.startswith("docs/modules/")
                           else 3 if path.startswith("docs/dev/") else 2, path)
    index = {}
    for path, text in documents:
        for token in set(re.findall(r"[A-Za-z_]\w{3,}", text)):
            index.setdefault(token, []).append(path)
    for sym in symbols:
        if sym["k"] in TYPE_KINDS or sym["k"] in ("macro",) or (sym["k"] in ("function", "var") and not sym["c"]):
            paths = index.get(sym["n"].split("::")[-1].split("<")[0], [])
            if paths:
                sym["d"] = sorted(paths, key=weight)[:6]
