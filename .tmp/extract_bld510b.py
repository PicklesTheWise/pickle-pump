from pypdf import PdfReader
import re
pdf = PdfReader('BLD-510B_user_manual.pdf')
keys = re.compile(r'PWM|AVI|VR|GND|VCC|EN|ENABLE|DIR|BRK|BRAKE|RUN|speed|analog|voltage|0-5|5V|input', re.I)
for i, p in enumerate(pdf.pages, 1):
    t = (p.extract_text() or '').splitlines()
    hits = [ln.strip() for ln in t if keys.search(ln)]
    if hits:
        print(f'--- PAGE {i} ---')
        for h in hits[:60]:
            print(h)
