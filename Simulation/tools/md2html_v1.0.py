"""Convierte los .md de Simulation/Docs a .html con el estilo GIAR (como GIAR-ORION).
Requiere pandoc en el PATH.  Uso: python md2html_v1.0.py <archivo.md> [...]"""
import subprocess, sys, os, re
HERE = os.path.dirname(os.path.abspath(__file__))
CSS = os.path.join(HERE, '..', 'Docs', 'giar_doc_style_v1.0.css')
for md in sys.argv[1:]:
    html = os.path.splitext(md)[0] + '.html'
    title = open(md, encoding='utf-8').readline().lstrip('# ').strip()
    m = re.search(r'_v(\d+\.\d+)\.md$', md)
    if m: title += f' v{m.group(1)}'
    css = open(CSS, encoding='utf-8').read()
    hdr = os.path.join(HERE, '_hdr.html')
    open(hdr, 'w', encoding='utf-8').write(f'<style>\n{css}\n</style>\n')
    subprocess.run(['pandoc', md, '-s', '--toc', '--toc-depth=3', '-f', 'gfm+pipe_tables',
                    '-H', hdr, '--metadata', f'title={title}', '-o', html], check=True)
    os.remove(hdr)
    print('->', html)
