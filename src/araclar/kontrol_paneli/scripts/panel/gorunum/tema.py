"""
Açık tema, güneşte okunacak kontrastta: beyaz yüzeyler, koyu yazı, tek vurgu rengi (mavi).
Yeşil / sarı / kırmızı sadece anlam taşır (sürüş kararı, adım sonucu, hata).
"""

import html
import os

from python_qt_binding.QtGui import QColor, QFont, QFontDatabase

RENK = {
    "zemin": "#e8ecf0", "yuzey": "#ffffff", "cizgi": "#cfd6dd", "cizgi_koyu": "#8c98a4",
    "yazi": "#10181f", "soluk": "#43505c", "silik": "#63707c",
    "birincil": "#1f5fd0", "birincil_koyu": "#174aa5", "birincil_acik": "#e1ebfc",
    "basari": "#11703f", "uyari": "#8a5600", "hata": "#c4201f", "hata_koyu": "#9c1514",
    "basari_zemin": "#dff2e7", "uyari_zemin": "#fdf0d2", "hata_zemin": "#fde4e3",
    "asfalt": "#2a343d",
}

# Karar şeridi: durum → (zemin, yazı)
SERIT = {
    "gidiyor": ("#13804a", "#ffffff"), "dikkat": ("#f6b90b", "#1c1400"), "dur": ("#c4201f", "#ffffff"),
    "frende": (RENK["asfalt"], "#ffffff"), "kapali": ("#d3dae1", RENK["soluk"]),
}

SIMGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "simge").replace("\\", "/")
LOGO = os.path.join(SIMGE, "logo.png")     # ZBEÜ OVAT


def renk(ad):
    return QColor(RENK.get(ad, ad))


def renkli(metin, ad, kalin=False):
    """Zengin metin içinde renkli parça (metin HTML'e kaçırılır)."""
    m = html.escape(str(metin))
    if kalin:
        m = f"<b>{m}</b>"
    return f"<span style='color:{RENK.get(ad, ad)}'>{m}</span>"


def _stil():
    r = RENK
    serit = "\n".join(
        f'QFrame#karar[durum="{ad}"] {{ background: {zemin}; }} QFrame#karar[durum="{ad}"] QLabel {{ color: {yazi}; }}'
        for ad, (zemin, yazi) in SERIT.items())
    return f"""
    QWidget {{ color: {r['yazi']}; }}
    QMainWindow, QDialog {{ background: {r['zemin']}; }}
    QScrollArea, QScrollArea > QWidget > QWidget {{ background: transparent; border: none; }}
    QFrame#kart {{ background: {r['yuzey']}; border: 1px solid {r['cizgi']}; border-radius: 8px; }}
    QFrame#ayrac {{ background: {r['cizgi']}; max-height: 1px; min-height: 1px; border: none; }}
    QLabel[rol="baslik"] {{ font-size: 13pt; font-weight: 600; }}
    QLabel[rol="kart_baslik"] {{ font-size: 12pt; font-weight: 600; }}
    QLabel[rol="ad"] {{ font-weight: 600; }}
    QLabel[rol="soluk"] {{ color: {r['soluk']}; }}
    QLabel[rol="silik"] {{ color: {r['silik']}; font-size: 10pt; }}
    QLabel[rol="buyuk"] {{ font-size: 20pt; font-weight: 700; }}
    QLabel[rol="sure"] {{ font-size: 52pt; font-weight: 700; }}
    QLabel[rol="uyari_kutu"] {{ background: {r['uyari_zemin']}; color: {r['uyari']}; border-radius: 5px; padding: 7px 10px; }}
    QLabel[rol="hata_kutu"] {{ background: {r['hata_zemin']}; color: {r['hata']}; border-radius: 5px; padding: 7px 10px; }}

    QFrame#karar {{ border-radius: 8px; }}
    QFrame#karar QLabel#karar_ad {{ font-size: 30pt; font-weight: 700; }}
    QFrame#karar QLabel#karar_neden {{ font-size: 13pt; }}
    {serit}

    QPushButton {{ background: {r['yuzey']}; border: 1px solid {r['cizgi_koyu']}; border-radius: 5px;
                  padding: 6px 14px; min-height: 22px; }}
    QPushButton:hover {{ border-color: {r['birincil']}; color: {r['birincil_koyu']}; }}
    QPushButton:focus {{ border: 2px solid {r['birincil']}; padding: 5px 13px; }}
    QPushButton:checked {{ background: {r['birincil_acik']}; border-color: {r['birincil']}; color: {r['birincil_koyu']}; }}
    QPushButton:disabled {{ color: {r['silik']}; border-color: {r['cizgi']}; background: {r['zemin']}; }}
    QPushButton[tur="birincil"] {{ background: {r['birincil']}; color: white; border: none; font-weight: 600; }}
    QPushButton[tur="birincil"]:hover {{ background: {r['birincil_koyu']}; color: white; }}
    QPushButton[tur="tehlike"], QPushButton[tur="fren"] {{ background: {r['hata']}; color: white; border: none; font-weight: 600; }}
    QPushButton[tur="tehlike"]:hover, QPushButton[tur="fren"]:hover {{ background: {r['hata_koyu']}; color: white; }}
    QPushButton[tur="fren"] {{ font-size: 18pt; font-weight: 700; border-radius: 8px; min-height: 84px; }}
    QPushButton[boy="buyuk"] {{ min-height: 32px; }}
    QPushButton[tur="birincil"]:focus, QPushButton[tur="tehlike"]:focus, QPushButton[tur="fren"]:focus {{
        border: 2px solid {r['yazi']}; }}
    QPushButton[tur="birincil"]:disabled, QPushButton[tur="tehlike"]:disabled, QPushButton[tur="fren"]:disabled {{
        background: {r['cizgi']}; color: {r['silik']}; border: none; }}

    QLineEdit, QComboBox, QDoubleSpinBox, QSpinBox {{ background: {r['yuzey']}; border: 1px solid {r['cizgi_koyu']};
        border-radius: 5px; padding: 4px 8px; min-height: 24px; }}
    QLineEdit:focus, QComboBox:focus, QDoubleSpinBox:focus {{ border: 2px solid {r['birincil']}; padding: 3px 7px; }}
    QLineEdit:disabled, QComboBox:disabled, QDoubleSpinBox:disabled {{ color: {r['silik']}; background: {r['zemin']};
        border-color: {r['cizgi']}; }}
    QDoubleSpinBox[rol="ayar"] {{ font-size: 15pt; font-weight: 600; min-height: 32px; }}
    QComboBox::drop-down {{ border: none; width: 26px; }}
    QComboBox::down-arrow {{ image: url({SIMGE}/ok_asagi.svg); width: 12px; height: 12px; }}
    QComboBox QAbstractItemView {{ background: {r['yuzey']}; border: 1px solid {r['cizgi_koyu']};
        selection-background-color: {r['birincil_acik']}; selection-color: {r['yazi']}; }}

    QCheckBox, QRadioButton {{ spacing: 9px; background: transparent; }}
    QCheckBox:disabled, QRadioButton:disabled {{ color: {r['soluk']}; }}
    QCheckBox::indicator {{ width: 16px; height: 16px; border-radius: 4px; border: 1px solid {r['cizgi_koyu']};
        background: {r['yuzey']}; }}
    QCheckBox::indicator:checked {{ background: {r['birincil']}; border-color: {r['birincil']};
        image: url({SIMGE}/tik.svg); }}
    QCheckBox::indicator:checked:disabled {{ background: {r['cizgi_koyu']}; border-color: {r['cizgi_koyu']}; }}
    QCheckBox:focus {{ color: {r['birincil_koyu']}; }}
    QRadioButton[tur="parca"] {{ background: {r['yuzey']}; border: 1px solid {r['cizgi_koyu']}; padding: 8px 12px;
        spacing: 0px; border-radius: 5px; }}
    QRadioButton[tur="parca"]::indicator {{ width: 0px; height: 0px; border: none; }}
    QRadioButton[tur="parca"]:hover {{ border-color: {r['birincil']}; }}
    QRadioButton[tur="parca"]:checked {{ background: {r['birincil_acik']}; border: 2px solid {r['birincil']};
        padding: 7px 11px; color: {r['birincil_koyu']}; font-weight: 600; }}
    QRadioButton[tur="parca"]:disabled {{ background: {r['zemin']}; border-color: {r['cizgi']}; color: {r['silik']}; }}

    QListWidget {{ background: {r['yuzey']}; border: 1px solid {r['cizgi']}; border-radius: 5px; outline: none; }}
    QListWidget::item {{ padding: 7px 8px; border: none; border-bottom: 1px solid {r['zemin']}; color: {r['yazi']}; }}
    QListWidget::item:selected {{ background: {r['birincil_acik']}; color: {r['yazi']}; }}
    QListWidget:focus {{ border-color: {r['birincil']}; }}
    QTabBar, QTabBar::tab {{ background: transparent; }}
    QTabBar::tab {{ border: none; border-bottom: 3px solid transparent; padding: 11px 16px 9px 16px;
        color: {r['soluk']}; font-size: 11pt; }}
    QTabBar::tab:selected {{ color: {r['yazi']}; border-bottom-color: {r['birincil']}; }}
    QTabBar::tab:hover {{ color: {r['yazi']}; }}
    QFrame#ust_bant {{ background: {r['yuzey']}; border-bottom: 1px solid {r['cizgi']}; }}
    QScrollBar:vertical {{ background: transparent; width: 10px; margin: 0; }}
    QScrollBar::handle:vertical {{ background: {r['cizgi_koyu']}; border-radius: 4px; min-height: 30px; }}
    QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
    QToolTip {{ background: {r['yuzey']}; color: {r['yazi']}; border: 1px solid {r['cizgi_koyu']}; }}
    """


def uygula(app):
    app.setStyle("Fusion")
    f = QFont(app.font())
    if "Open Sans" in QFontDatabase().families():    # gerçek yarı kalın / kalın kesimleri var (Ubuntu Sans
        f.setFamily("Open Sans")                     # değişken font: Qt 5 kalını yapay üretiyor)
    f.setPointSizeF(11.0)
    app.setFont(f)
    app.setStyleSheet(_stil())
