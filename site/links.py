#!/usr/bin/env python3
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

"""The links of the site.

links.py prepare DIR  copies the pages of the guide into DIR and corrects their relative links.
links.py check SITE   fails on a broken internal link of the landing page and the guide, also into api/.
"""

import os
import re
import subprocess
import sys
from html.parser import HTMLParser
from urllib.parse import unquote, urljoin, urlsplit

REPO = "https://github.com/kkuzar/RustyJolt"
SITE = "https://kkuzar.github.io/RustyJolt/"
JOLT = "third_party/JoltPhysics"  # The submodule with the C++ source

# Pages that are elsewhere in the repository, by their name in the book
REFERENCE = {
    "migration.md": "docs/migration.md",
    "bindings.md": "crates/rustyjolt-ffi/README.md",
    "verification.md": "docs/verification.md",
    "benchmarks.md": "BENCHMARKS.md",
    "roadmap.md": "ROADMAP.md",
}


def prepare(out):
    summary = open("site/SUMMARY.md", encoding="utf-8").read()
    pages = {name: REFERENCE.get(name, "docs/guide/" + name) for name in re.findall(r"\]\(([^)]+\.md)\)", summary)}
    in_book = {source: name for name, source in pages.items()}
    os.makedirs(out, exist_ok=True)
    for name, source in pages.items():

        def fix(match):
            before, url = match.groups()
            path, mark, anchor = url.partition("#")
            if not path or urlsplit(path).scheme or path.startswith("/"):
                return match[0]
            target = os.path.normpath(os.path.join(os.path.dirname(source), path))
            if target in in_book:
                return before + in_book[target] + mark + anchor
            if target == JOLT or target.startswith(JOLT + "/"):
                # To the repository of Jolt, at the commit of the submodule
                commit = subprocess.check_output(["git", "rev-parse", "HEAD:" + JOLT], text=True).strip()
                return f"{before}https://github.com/jrouwe/JoltPhysics/tree/{commit}{target[len(JOLT) :]}{mark}{anchor}"
            if os.path.exists(target):
                kind = "tree" if os.path.isdir(target) else "blob"
                return f"{before}{REPO}/{kind}/master/{target}{mark}{anchor}"
            return match[0]  # A link inside the site, for example to ../api/. `check` sees if it is broken.

        with open(source, encoding="utf-8") as f:
            text = f.read()
        # `](url)` and `[name]: url`
        text = re.sub(r"(\]\(|^\[[^\]\n]+\]:[ \t]+)([^)\s]+)", fix, text, flags=re.M)
        with open(os.path.join(out, name), "w", encoding="utf-8") as f:
            f.write(text)


class Page(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.links, self.ids = [], set()
        with open(path, encoding="utf-8") as f:
            self.feed(f.read())

    def handle_starttag(self, tag, attrs):
        for key, value in attrs:
            if key in ("href", "src") and value:
                self.links.append(value)
            elif key == "id" or (key == "name" and tag == "a"):
                self.ids.add(value)


def check(site):
    pages, broken, count = {}, [], 0

    def page(path):
        if path not in pages:
            pages[path] = Page(path)
        return pages[path]

    for folder, folders, files in os.walk(site):
        if folder == site:
            folders.remove("api")  # rustdoc makes it; only the links into it are checked
        for file in sorted(files):
            if not file.endswith(".html"):
                continue
            source = os.path.join(folder, file)
            here = SITE + os.path.relpath(source, site).replace(os.sep, "/")
            for link in page(source).links:
                url = urlsplit(urljoin(here, link))
                if not url.geturl().startswith(SITE.rstrip("/")):
                    # Elsewhere. But a path from the root of the host, for example /guide/, leaves the site.
                    if url.netloc == urlsplit(SITE).netloc and not urlsplit(link).netloc:
                        broken.append(f"{source}: {link}")
                    continue
                count += 1
                target = os.path.join(site, unquote(url.geturl()[len(SITE) :].split("#")[0].split("?")[0]))
                if os.path.isdir(target):
                    target = os.path.join(target, "index.html")
                anchor = unquote(url.fragment)
                if not os.path.isfile(target) or (
                    anchor not in ("", "top") and target.endswith(".html") and anchor not in page(target).ids
                ):
                    broken.append(f"{source}: {link}")
    if broken:
        sys.exit("Broken links:\n" + "\n".join(sorted(set(broken))))
    print(f"{count} internal links are correct")


if __name__ == "__main__":
    command, folder = sys.argv[1:]
    {"prepare": prepare, "check": check}[command](folder)
