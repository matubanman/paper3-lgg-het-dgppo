"""Convert Pandoc LaTeX drafts into clean IEEEtran and single-column compilable TeX files."""

from __future__ import annotations

import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]

DOUBLE_COL_FIGURES = (
    "results/connectivity_architecture.pdf",
    "results/connectivity_topology_snapshots.pdf",
    "results/connectivity_office_retrieval_figure.pdf",
)


def resolve_raw_table_cites(text: str) -> str:
    """Map raw \\cite{k1,k2} inside raw LaTeX tables to Pandoc citeproc links."""
    bib_map: dict[str, str] = {}
    for m in re.finditer(
        r"\\bibitem\[\\citeproctext\]\{ref-([^}]+)\}\s*\\CSLLeftMargin\{\{\[\}(\d+)\{\]\}",
        text,
    ):
        bib_map[m.group(1).strip()] = m.group(2).strip()

    def _repl(match: re.Match[str]) -> str:
        raw_arg = match.group(1)
        keys = [k.strip() for k in raw_arg.split(",") if k.strip()]
        parts = []
        for k in keys:
            k_clean = k[4:] if k.startswith("ref-") else k
            num = bib_map.get(k_clean)
            if num is not None:
                parts.append(f"{{[}}{num}{{]}}")
            else:
                parts.append(f"[?{k_clean}]")
        return ", ".join(parts)

    return re.sub(r"\\cite\{([^}]+)\}", _repl, text)


def fit_tables_to_width(text: str, *, double_col_mode: bool) -> str:
    """Scale tabular blocks cleanly to \\textwidth (table*) or \\columnwidth (table)."""
    def _wrap_table_star(match: re.Match[str]) -> str:
        body = match.group(1)
        body = re.sub(
            r"(\\begin\{tabular\}.*?\\end\{tabular\})",
            lambda m: f"\\resizebox{{\\textwidth}}{{!}}{{%\n{m.group(1)}%\n}}",
            body,
            flags=re.S,
        )
        env = "table*" if double_col_mode else "table"
        opt = "[!t]" if double_col_mode else "[!htbp]"
        return f"\\begin{{{env}}}{opt}{body}\\end{{{env}}}"

    def _wrap_table_single(match: re.Match[str]) -> str:
        body = match.group(1)
        if "\\resizebox" in body:
            return match.group(0)
        target_w = r"\columnwidth" if double_col_mode else r"0.82\textwidth"
        body = re.sub(
            r"(\\begin\{tabular\}.*?\\end\{tabular\})",
            lambda m: f"\\resizebox{{{target_w}}}{{!}}{{%\n{m.group(1)}%\n}}",
            body,
            flags=re.S,
        )
        opt = "[!t]" if double_col_mode else "[!htbp]"
        return f"\\begin{{table}}{opt}{body}\\end{{table}}"

    text = re.sub(r"\\begin\{table\*\}(?:\[[^\]]*\])?(.*?)\\end\{table\*\}", _wrap_table_star, text, flags=re.S)
    text = re.sub(r"\\begin\{table\}(?:\[[^\]]*\])?(.*?)\\end\{table\}", _wrap_table_single, text, flags=re.S)
    return text


def polish_single_col_tex(tex_path: Path) -> None:
    """Add booktabs/array, resolve table cites, and fit wide tables to \\textwidth."""
    text = tex_path.read_text(encoding="utf-8")
    if "\\usepackage{booktabs}" not in text:
        text = text.replace(
            "\\usepackage{amsmath,amssymb}",
            "\\usepackage{amsmath,amssymb}\n\\usepackage{booktabs}\n\\usepackage{array}",
            1,
        )
    text = resolve_raw_table_cites(text)
    text = fit_tables_to_width(text, double_col_mode=False)
    tex_path.write_text(text, encoding="utf-8")


def main() -> None:
    source = ROOT / "manuscript_en_draft.tex"
    target = ROOT / "manuscript_en_ieee.tex"
    raw_en = source.read_text(encoding="utf-8")

    # Build IEEEtran two-column master TeX BEFORE single-column table* conversion.
    text = raw_en
    text = re.sub(r"\\documentclass\[\s*\]\{article\}", r"\\documentclass[journal]{IEEEtran}", text, count=1)
    text = re.sub(r"\\usepackage\[[^\]]*\]\{geometry\}\n?", "", text)
    if "\\usepackage{booktabs}" not in text:
        text = text.replace(
            "\\usepackage{amsmath,amssymb}",
            "\\usepackage{amsmath,amssymb}\n\\usepackage{booktabs}\n\\usepackage{array}",
            1,
        )
    text = text.replace(
        "\\setcounter{secnumdepth}{-\\maxdimen} % remove section numbering",
        "\\setcounter{secnumdepth}{-\\maxdimen} % headings carry explicit IEEE labels",
    )
    text = re.sub(
        r"\\makeatletter\n\\@ifundefined\{KOMAClassName\}\{.*?\\makeatother\n",
        "",
        text,
        flags=re.S,
    )
    text = resolve_raw_table_cites(text)
    text = fit_tables_to_width(text, double_col_mode=True)

    # Extract H1 title into \title{...}\author{}.
    m_title = re.search(
        r"\\begin\{document\}\s*\\section\{(.*?)\}\\label\{[^}]+\}",
        text,
        flags=re.S,
    )
    if m_title:
        clean_title = " ".join(m_title.group(1).split())
        header_insert = f"\\title{{{clean_title}}}\n\\author{{}}\n\\begin{{document}}\n\\maketitle"
        text = text[: m_title.start()] + header_insert + text[m_title.end() :]

    # Convert Abstract and Index Terms into IEEEtran environments.
    text = re.sub(r"\\subsection\{Abstract\}\\label\{[^}]+\}", r"\\begin{abstract}", text, count=1)
    text = re.sub(
        r"\\subsection\{Index Terms\}\\label\{[^}]+\}",
        r"\\end{abstract}\n\\begin{IEEEkeywords}",
        text,
        count=1,
    )

    first_body = re.search(r"(\\begin\{figure|\\subsection\{I\.\s)", text)
    if first_body and "\\begin{IEEEkeywords}" in text and "\\end{IEEEkeywords}" not in text:
        idx = first_body.start()
        text = text[:idx] + "\\end{IEEEkeywords}\n\n" + text[idx:]

    # Promote multi-line Roman sections, Appendix, and References to \section, and lettered subsections to \subsection.
    text = re.sub(
        r"\\subsection\{((?:[IVX]+\.|Appendix\b|References\b)[^}]*)\}",
        lambda m: f"\\section{{{m.group(1)}}}",
        text,
    )
    text = re.sub(r"\\subsubsection\{", r"\\subsection{", text)

    # Format double-column figure* vs single-column figure[!t].
    def _format_figure(match: re.Match[str]) -> str:
        block = match.group(0)
        is_double = any(fig_path in block for fig_path in DOUBLE_COL_FIGURES)
        env = "figure*" if is_double else "figure"
        width_cmd = r"\textwidth" if is_double else r"\columnwidth"
        block = re.sub(
            r"^\\begin\{figure\}(?:\[[^\]]*\])?",
            lambda _: f"\\begin{{{env}}}[!t]",
            block,
        )
        block = re.sub(
            r"\\end\{figure\}$",
            lambda _: f"\\end{{{env}}}",
            block,
        )
        block = re.sub(
            r"\\pandocbounded\{\\includegraphics\[[^\]]*\]\{([^}]+)\}\}",
            lambda m: f"\\includegraphics[width={width_cmd}]{{{m.group(1)}}}",
            block,
        )
        block = re.sub(
            r"\\includegraphics\[[^\]]*\]\{([^}]+)\}",
            lambda m: f"\\includegraphics[width={width_cmd}]{{{m.group(1)}}}",
            block,
        )
        return block

    text = re.sub(r"\\begin\{figure\}.*?\\end\{figure\}", _format_figure, text, flags=re.S)
    target.write_text(text, encoding="utf-8")

    # Polish single-column English and Chinese TeX files too.
    polish_single_col_tex(source)
    zh_tex = ROOT / "manuscript_zh_draft.tex"
    if zh_tex.exists():
        polish_single_col_tex(zh_tex)

    print(target)


if __name__ == "__main__":
    main()
