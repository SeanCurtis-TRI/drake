import json
import unittest

from tools.release_engineering import website_scan as mut


class TestWebsiteScan(unittest.TestCase):
    def test_counts(self):
        self.assertEqual(
            mut.count_pydrake_modules(
                '<a href="pydrake.math.html"></a><a href="pydrake.math.html">'
                '</a><a href="pydrake.all.html"></a>'
            ),
            2,
        )
        self.assertEqual(
            mut.tutorial_pages('<a href="./b_c.html"></a><a href="./a.html">'),
            ["a", "b_c"],
        )

    def test_doxygen_classes(self):
        page = (
            '<a class="el" href="namespacedrake.html">'
            '<a class="el" href="classdrake_1_1A.html">'
            '<a class="el" href="classdrake_1_1A.html#x">'
            '<a class="el" href="structdrake_1_1B.html">'
        )
        self.assertEqual(mut.count_doxygen_classes(page), 2)

    def test_scan_ignores_style_and_script(self):
        dom = (
            "<style>.merror {color: red} /* Generic.Traceback */</style>"
            "<script>throw new Error('x')</script>"
            '<span class="MathJax">x</span><p>All good.</p>'
        )
        r = mut.scan_rendered(dom)
        self.assertEqual(r["formulas"], 1)
        self.assertEqual(r["mathjax_errors"], 0)
        self.assertEqual(r["raw_tex"], [])
        self.assertEqual(r["problems"], [])

    def test_scan_finds_problems(self):
        dom = (
            '<span class="MathJax merror">bad</span>'
            "<pre>Traceback (most recent call last)\nValueError: no</pre>"
            "<p>Leftover \\frac{a}{b}</p>"
        )
        r = mut.scan_rendered(dom)
        self.assertEqual(r["mathjax_errors"], 1)
        self.assertEqual(len(r["raw_tex"]), 1)
        self.assertIn("Traceback", r["problems"])
        self.assertIn("ValueError", r["problems"])

    def test_except_clause_is_not_a_problem(self):
        r = mut.scan_rendered("<pre>except RuntimeError as err:</pre>")
        self.assertEqual(r["problems"], [])

    def test_unmatched_formulas(self):
        notebook = json.dumps(
            {
                "cells": [
                    {"cell_type": "markdown", "source": ["Let $x+1$ and "]},
                    {"cell_type": "markdown", "source": ["$$ y = 2 $$"]},
                    {"cell_type": "code", "source": ["print('$z$')"]},
                ]
            }
        )
        dom = '<script type="math/tex">x + 1</script>'
        self.assertEqual(mut.unmatched_formulas(notebook, dom), ["y = 2"])
