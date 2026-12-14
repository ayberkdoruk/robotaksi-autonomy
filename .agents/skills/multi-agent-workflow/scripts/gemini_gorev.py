#!/usr/bin/env python3
"""Antigravity CLI (agy) ile Gemini'ye görev gönderir, sonucu denetler.

  gemini_gorev.py --gorev gorev.md                      salt okunur
  gemini_gorev.py --gorev gorev.md --yaz src/a.cpp src/b   yalnız bu yollara yazabilir
  gemini_gorev.py --gorev duzeltme.md --yaz src/a.cpp --devam <conversation_id>
  gemini_gorev.py --parmak-izi                          çalışma ağacının özeti (Sonnet denetimi için)

Çıkış: 0 tamam, 2 agy hatası, 3 izin reddi / boş yanıt, 4 kapsam dışı değişiklik.
İzinler yalnız bu oturum için ve yalnız sıkılaştırılır (--settings permissions.deny).
"""
import argparse, fnmatch, hashlib, json, os, subprocess, sys
from pathlib import Path

MODEL = 'gemini-4-hydrogen-high'
GIZLI = ('.env', '.env.*', '*.pem', '*.key', 'id_rsa*', 'id_ed25519*', '*credentials*')
EV_GIZLI = ('.ssh', '.gnupg', '.aws', '.config', '.netrc', '.git-credentials',
            '.claude.json', '.claude/.credentials.json')
ATLA = {'.git', 'build', 'install', 'log'}


def git(kok, *a):
    return subprocess.run(['git', *a], cwd=kok, check=True, capture_output=True).stdout


def parmak_izi(kok):
    """HEAD + izlenen ve yeni dosyaların özeti; git'in görmediği CLAUDE.md de dahil."""
    adlar = set(git(kok, 'ls-files', '-z', '--cached', '--others', '--exclude-standard').decode().split('\0'))
    adlar = (adlar | {'CLAUDE.md'}) - {''}
    iz = {'(HEAD)': git(kok, 'rev-parse', 'HEAD').decode().strip(),
          '(index)': hashlib.sha256(git(kok, 'ls-files', '-s')).hexdigest(),
          '(stash)': git(kok, 'stash', 'list').decode()}
    for ad in adlar:
        yol = kok / ad
        if yol.is_symlink():
            iz[ad] = os.readlink(yol)
        elif yol.is_file():
            iz[ad] = hashlib.sha256(yol.read_bytes()).hexdigest()
    return iz


def icinde(yol, ust):
    return yol == ust or ust in yol.parents


def yazma_yasaklari(izinli):
    """Kökten izinli yollara inerken yol üstünde olmayan her komşuyu yasaklar.
    Komşu klasöre açılacak YENİ dosyalar kalır; onları parmak izi yakalar."""
    if not izinli:
        return ['write_file(*)']
    yasak, sira = [], [Path('/')]
    while sira:
        for alt in sorted(sira.pop().iterdir()):
            if alt.is_symlink():
                # İzinli yolu kapsayan bağ yasaklanırsa hedefi de kilitlenir
                if not any(icinde(p, alt.resolve()) for p in izinli):
                    yasak.append(f'write_file({alt})')
            elif alt in izinli:
                continue
            elif any(icinde(p, alt) for p in izinli):
                sira.append(alt)
            else:
                yasak.append(f'write_file({alt})')
    return yasak


def okuma_yasaklari(kok):
    yollar = [Path.home() / a for a in EV_GIZLI]
    for d, alt, dosyalar in os.walk(kok):
        alt[:] = [a for a in alt if a not in ATLA]
        yollar += [Path(d) / f for f in dosyalar if any(fnmatch.fnmatch(f, g) for g in GIZLI)]
    return [f'read_file({y})' for y in yollar]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--gorev', help='görev metni dosyası, "-" ise stdin')
    ap.add_argument('--yaz', nargs='+', default=[], metavar='YOL', help='yazılabilecek yollar (depo köküne göre)')
    ap.add_argument('--devam', metavar='ID', help='önceki conversation_id')
    ap.add_argument('--dakika', type=int, default=30)
    ap.add_argument('--parmak-izi', action='store_true')
    s = ap.parse_args()

    kok = Path(git('.', 'rev-parse', '--show-toplevel').decode().strip()).resolve()
    if s.parmak_izi:
        print(hashlib.sha256(json.dumps(parmak_izi(kok), sort_keys=True).encode()).hexdigest())
        return 0
    if not s.gorev:
        ap.error('--gorev gerekli')
    izinli = [(kok / y).resolve() for y in s.yaz]
    for p in izinli:
        if p == kok or not icinde(p, kok) or icinde(p, kok / '.git'):
            ap.error(f'--yaz depo içinde belirli bir yol olmalı: {p}')

    metin = sys.stdin.read() if s.gorev == '-' else Path(s.gorev).read_text()
    kapsam = ('Yalnız şu yollara yaz: ' + ', '.join(s.yaz)) if s.yaz else \
        'SALT OKUNUR görev: hiçbir dosya oluşturma, değiştirme, silme'
    onsoz = (f'Çalışma kökü: {kok}\nKurallar:\n- {kapsam}.\n'
             '- Kabuk komutu çalıştırma (kapalı); dosyaları tam yolla oku. Testleri yönetici çalıştırır.\n'
             '- Önce CLAUDE.md ve .md/MIMARI.md kurallarına bak. Bir işlem izinle engellenirse aşmaya çalışma, yaz.\n'
             '- Onay bekleme, plan dosyası oluşturma; raporu doğrudan yanıt olarak yaz.\n\n'
             # Komut kapalıyken Gemini'nin dizin listeleme / arama aracı yok
             'Depodaki dosyalar:\n' + git(kok, 'ls-files').decode() + '\nGÖREV:\n')
    ayar = {'permissions': {'deny': ['command(*)', 'mcp(*)'] + yazma_yasaklari(izinli) + okuma_yasaklari(kok)}}
    komut = ['agy', '-p', onsoz + metin, '--model', MODEL, '--output-format', 'json',
             '--print-timeout', f'{s.dakika}m', '--settings', json.dumps(ayar)]
    if s.devam:
        komut += ['--conversation', s.devam]

    once = parmak_izi(kok)
    hata, v = None, {}
    try:
        p = subprocess.run(komut, cwd=kok, stdin=subprocess.DEVNULL, capture_output=True, text=True,
                           timeout=s.dakika * 60 + 60)
        try:
            v = json.loads(p.stdout)
        except ValueError:
            hata = f'JSON yok (rc={p.returncode}): {(p.stderr or p.stdout)[-800:]}'
        else:
            if p.returncode or v.get('status') != 'SUCCESS':
                hata = v.get('error') or f"status={v.get('status')} rc={p.returncode}"
    except subprocess.TimeoutExpired:
        hata = 'agy süre sınırında kapanmadı'
    except FileNotFoundError:
        hata = 'agy bulunamadı'
    sonra = parmak_izi(kok)

    degisen = sorted(a for a in once.keys() | sonra.keys() if once.get(a) != sonra.get(a))
    disi = [a for a in degisen if not any(icinde(kok / a, p) for p in izinli)]
    kod, sonuc = 0, 'TAMAM'
    # agy izin reddinde SUCCESS + boş yanıt + rc 0 döndürür
    if v.get('denied_actions') or not v.get('response', '').strip():
        kod, sonuc = 3, 'IZIN_REDDI_VEYA_BOS'
    if hata:
        kod, sonuc = 2, 'AGY_HATASI'
    if disi:
        kod, sonuc = 4, 'KAPSAM_DISI_DEGISIKLIK'
    print(json.dumps({'sonuc': sonuc, 'hata': hata, 'kok': str(kok), 'model_istenen': MODEL,
                      'conversation_id': v.get('conversation_id'), 'status': v.get('status'),
                      'denied_actions': v.get('denied_actions'), 'sure_sn': v.get('duration_seconds'),
                      'degisen': degisen, 'kapsam_disi': disi, 'response': v.get('response')},
                     ensure_ascii=False, indent=2))
    return kod


if __name__ == '__main__':
    sys.exit(main())
