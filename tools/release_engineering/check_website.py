"""Checks the drake.mit.edu documentation for regressions before a release
(release playbook, "Prior to release" step 9). Read-only.

- Python API: the module index lists every pydrake package.
- C++ API: reports the number of topics and classes.
- Tutorials: renders every tutorial with headless Chrome (so MathJax runs),
  then reports per page the number of rendered formulas, MathJax errors, raw
  TeX left in the text, and error/warning words in the output; and checks
  that every formula in the source notebook was rendered.

A person should still glance at a few pages; this catches what can be
counted.

Usage (needs google-chrome or chromium for the tutorial rendering):

  bazel run //tools/release_engineering:check_website -- \
      --work_dir /tmp/drake-website-check
"""

import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import urllib.request

from tools.release_engineering import website_scan

_SITE = "https://drake.mit.edu"


def _fetch(url):
    with urllib.request.urlopen(url, timeout=60) as f:
        return f.read().decode("utf-8", errors="replace")


def _find_chrome():
    for name in ("google-chrome", "chromium", "chromium-browser"):
        path = shutil.which(name)
        if path:
            return path
    return None


def _render(chrome, url, profile_dir):
    return subprocess.run(
        [
            chrome,
            "--headless=new",
            "--disable-gpu",
            "--no-sandbox",
            f"--user-data-dir={profile_dir}",
            "--virtual-time-budget=20000",
            "--dump-dom",
            url,
        ],
        capture_output=True,
        text=True,
        timeout=180,
        # Chrome can exit nonzero after dumping a usable DOM; an empty
        # result is treated as a render failure by the caller.
        check=False,
    ).stdout


def main():
    parser = argparse.ArgumentParser(
        prog="check_website",
        description=__doc__,
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument(
        "--work_dir",
        required=True,
        help="Empty scratch directory for the Chrome profile",
    )
    args = parser.parse_args()
    drake_root = Path(__file__).resolve().parent.parent.parent
    work = Path(args.work_dir)
    work.mkdir(parents=True, exist_ok=True)
    problems = []

    # Python API.
    n_modules = website_scan.count_pydrake_modules(
        _fetch(f"{_SITE}/pydrake/index.html")
    )
    packages = sorted(
        p.name
        for p in (drake_root / "bindings/pydrake").iterdir()
        if p.is_dir() and p.name not in ("test", "__pycache__")
    )
    print(f"pydrake index: {n_modules} modules; source packages: {packages}")
    index_html = _fetch(f"{_SITE}/pydrake/index.html")
    missing = [p for p in packages if f"pydrake.{p}.html" not in index_html]
    if missing:
        problems.append(f"pydrake index lacks: {missing}")

    # C++ API.
    topics = website_scan.count_doxygen_topics(
        _fetch(f"{_SITE}/doxygen_cxx/topics.html")
    )
    classes = website_scan.count_doxygen_classes(
        _fetch(f"{_SITE}/doxygen_cxx/annotated.html")
    )
    print(f"doxygen: {topics} topics, {classes} classes")
    if topics == 0 or classes == 0:
        problems.append("doxygen index looks empty")

    # Tutorials.
    pages = website_scan.tutorial_pages(_fetch(f"{_SITE}/tutorials/index.html"))
    notebooks = sorted(
        p.stem
        for p in (drake_root / "tutorials").glob("*.ipynb")
        if p.stem != "index"
    )
    print(f"tutorials: {len(pages)} linked, {len(notebooks)} notebooks")
    if sorted(pages) != notebooks:
        problems.append(
            f"tutorial index vs notebooks differ: "
            f"{sorted(set(pages) ^ set(notebooks))}"
        )
    chrome = _find_chrome()
    if chrome is None:
        print("No Chrome/Chromium found; skipping tutorial rendering.")
    else:
        print(f"{'page':42} {'math':>5} {'mjerr':>5} {'rawTeX':>6}  output")
        for page in pages:
            dom = _render(
                chrome, f"{_SITE}/tutorials/{page}.html", work / "profile"
            )
            if not dom:
                problems.append(f"{page}: render failed")
                continue
            r = website_scan.scan_rendered(dom)
            print(
                f"{page:42} {r['formulas']:5d} {r['mathjax_errors']:5d} "
                f"{len(r['raw_tex']):6d}  {', '.join(r['problems'])}"
            )
            if r["mathjax_errors"] or r["raw_tex"]:
                problems.append(f"{page}: MathJax problems")
            notebook = drake_root / "tutorials" / f"{page}.ipynb"
            if notebook.exists():
                lost = website_scan.unmatched_formulas(
                    notebook.read_text(), dom
                )
                if lost:
                    problems.append(f"{page}: formulas not rendered: {lost}")
        print(
            "(The output column lists error/warning words seen in the page; "
            "compare against the previous release's known noise.)"
        )

    print()
    if problems:
        print("PROBLEMS:")
        for p in problems:
            print(f"  - {p}")
        sys.exit(1)
    print("No problems found.")


if __name__ == "__main__":
    main()
