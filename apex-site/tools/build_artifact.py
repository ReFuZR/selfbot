"""Build the single-file preview (apex-site/index.html) from the production site in site/.
Images are inlined as data URIs because the Claude artifact sandbox can block canvas reads
of separate image files. Usage: python3 -I tools/build_artifact.py"""
import base64,re,pathlib
root=pathlib.Path(__file__).resolve().parent.parent
site=root/'site'
html=(site/'index.html').read_text()
css=(site/'styles.css').read_text()
js=(site/'app.js').read_text()
mime={'.webp':'image/webp','.png':'image/png','.jpg':'image/jpeg','.svg':'image/svg+xml'}
def uri(rel):
    p=site/rel;return f"data:{mime[p.suffix]};base64,"+base64.b64encode(p.read_bytes()).decode()
html=html.replace('<link rel="stylesheet" href="styles.css">',f'<style>\n{css}</style>')
html=html.replace('<script src="app.js" defer></script>\n','')
html=re.sub(r'<link rel="preload" href="img/maps.png" as="image">\n','',html)
html=re.sub(r'src="(img/[^"]+)"',lambda m:f'src="{uri(m.group(1))}"',html)
html=html.replace('href="favicon.svg"',f'href="{uri("favicon.svg")}"')
js=js.replace('load("img/maps.png")',f'load("{uri("img/maps.png")}")')
html=html.replace('</body>',f'<script>\n{js}</script>\n</body>')
(root/'index.html').write_text(html)
print(len(html))
