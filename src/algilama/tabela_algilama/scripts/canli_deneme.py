"""Seçilen Linux kamerasında tabela modelinin canlı çıktısını gösterir."""
import os
import sys
import threading
import tkinter as tk
from importlib.util import find_spec
from pathlib import Path
from queue import Empty, Queue
from tkinter import messagebox, ttk

MODEL = Path(__file__).resolve().parents[1] / "models" / "best.pt"


def kameralar():
    sonuc = {}
    for aygit in sorted(Path("/dev").glob("video[0-9]*")):
        bilgi = Path("/sys/class/video4linux") / aygit.name
        try:
            if (bilgi / "index").read_text().strip() != "0":
                continue
            ad = (bilgi / "name").read_text().strip()
        except OSError:
            ad = "Kamera"
        sonuc[f"{ad} ({aygit})"] = str(aygit)
    return sonuc


def sol_goz_kirp(kare):
    h, w = kare.shape[:2]
    if h > 0 and w >= 2 * h and w / float(h) >= 3.2:
        return kare[:, :w // 2]
    return kare


def foto_hazirla(goruntu, w, h):
    """RGB karesini en boy oranını koruyarak Tk tuvaline sığdırır."""
    w, h = max(1, w), max(1, h)
    try:
        from PIL import Image, ImageTk

        resim = Image.fromarray(goruntu)
        resim.thumbnail((w, h))
        return ImageTk.PhotoImage(resim)
    except ImportError:
        import numpy as np

        boy, en = goruntu.shape[:2]
        olcek = min(1.0, w / en, h / boy)
        if olcek < 1.0:
            w, h = max(1, round(en * olcek)), max(1, round(boy * olcek))
            x, y = np.arange(w) * en // w, np.arange(h) * boy // h
            goruntu = goruntu[y[:, None], x]
        boy, en = goruntu.shape[:2]
        ppm = f"P6\n{en} {boy}\n255\n".encode("ascii") + goruntu.tobytes()
        return tk.PhotoImage(data=ppm, format="PPM")


def algila(aygit, dur, kareler, durumlar):
    kamera = None
    try:
        import cv2
        from ultralytics import YOLO

        if dur.is_set():
            return
        kamera = cv2.VideoCapture(aygit, cv2.CAP_V4L2)
        if not kamera.isOpened():
            raise RuntimeError("Kamera açılamadı. Bağlantıyı, erişim iznini ve kamerayı kullanan uygulamaları kontrol edin.")
        model = YOLO(str(MODEL))
        while not dur.is_set():
            basarili, kare = kamera.read()
            if not basarili:
                raise RuntimeError("Kameradan görüntü alınamadı. Bağlantıyı kontrol edip yeniden başlatın.")
            kare = sol_goz_kirp(kare)
            sonuc = model.predict(kare, conf=0.35, imgsz=640, verbose=False)[0]
            goruntu = cv2.cvtColor(sonuc.plot(), cv2.COLOR_BGR2RGB)
            if kareler.full():
                try:
                    kareler.get_nowait()
                except Empty:
                    pass
            kareler.put_nowait((goruntu, len(sonuc.boxes)))
    except Exception as hata:
        durumlar.put(str(hata))
    finally:
        if kamera is not None:
            kamera.release()


class Deneme:
    def __init__(self, pencere):
        self.pencere = pencere
        pencere.title("Tabela algılama • Canlı deneme")
        pencere.geometry("920x640")
        satir = ttk.Frame(pencere, padding=10)
        satir.pack(fill="x")
        ttk.Label(satir, text="Kamera").pack(side="left")
        self.secim = ttk.Combobox(satir, state="readonly")
        self.secim.pack(side="left", padx=8, fill="x", expand=True)
        self.yenile = ttk.Button(satir, text="Yenile", command=self.tara)
        self.yenile.pack(side="left")
        self.dugme = ttk.Button(satir, text="Algılamayı başlat", command=self.degistir)
        self.dugme.pack(side="left", padx=(8, 0))
        self.durum = tk.StringVar()
        ttk.Label(pencere, textvariable=self.durum, padding=8, wraplength=850).pack(side="bottom", fill="x")
        self.ekran = tk.Canvas(pencere, bg="#16202a", highlightthickness=0)
        self.ekran.pack(fill="both", expand=True)
        self.resim = self.ekran.create_image(0, 0)
        self.isci = None
        self.zamanlayici = None
        self.tara()
        pencere.protocol("WM_DELETE_WINDOW", self.kapat)

    def tara(self):
        onceki = self.secim.get()
        self.aygitlar = kameralar()
        self.secim["values"] = list(self.aygitlar)
        self.secim.set(onceki if onceki in self.aygitlar else next(iter(self.aygitlar), ""))
        self.dugme.configure(state="normal" if self.aygitlar else "disabled")
        self.durum.set("Kamerayı seçip algılamayı başlatın." if self.aygitlar else "Kamera bulunamadı. Kamerayı bağlayıp Yenile’ye basın.")

    def degistir(self):
        if self.isci is not None:
            self.dur.set()
            self.dugme.configure(state="disabled")
            self.durum.set("Kamera kapatılıyor…")
            return
        self.dur = threading.Event()
        self.kareler, self.hatalar = Queue(maxsize=1), Queue()
        self.isci = threading.Thread(target=algila, args=(self.aygitlar[self.secim.get()], self.dur, self.kareler, self.hatalar), daemon=True)
        self.secim.configure(state="disabled")
        self.yenile.configure(state="disabled")
        self.dugme.configure(text="Durdur")
        self.durum.set("Kamera ve model hazırlanıyor…")
        self.isci.start()
        self.guncelle()

    def guncelle(self):
        self.zamanlayici = None
        try:
            goruntu, adet = self.kareler.get_nowait()
        except Empty:
            pass
        else:
            if not self.dur.is_set():
                w, h = self.ekran.winfo_width(), self.ekran.winfo_height()
                try:
                    self.foto = foto_hazirla(goruntu, w, h)
                    self.ekran.coords(self.resim, w // 2, h // 2)
                    self.ekran.itemconfigure(self.resim, image=self.foto)
                except Exception as hata:
                    self.dur.set()
                    mesaj = f"Görüntü gösterilemedi. {hata}"
                    self.hatalar.put(mesaj)
                    self.durum.set(mesaj)
                    self.dugme.configure(state="disabled")
                else:
                    self.durum.set(f"Canlı • Bu karede {adet} tabela")
        if self.isci.is_alive():
            self.zamanlayici = self.pencere.after(30, self.guncelle)
            return
        self.isci = None
        self.ekran.itemconfigure(self.resim, image="")
        self.secim.configure(state="readonly")
        self.yenile.configure(state="normal")
        self.dugme.configure(text="Algılamayı başlat", state="normal")
        self.durum.set(self.hatalar.get() if not self.hatalar.empty() else "Algılama durduruldu.")

    def kapat(self):
        if self.isci is not None:
            self.dur.set()
        if getattr(self, "zamanlayici", None) is not None:
            self.pencere.after_cancel(self.zamanlayici)
            self.zamanlayici = None
        if self.isci is not None:
            self.isci.join(timeout=2.0)
        self.pencere.destroy()


if __name__ == "__main__":
    if find_spec("ultralytics") is None:
        ortamlar = [os.getenv("TABELA_PYTHON"), "~/tabela_venv/bin/python",
                    "~/Desktop/tabela_model/.venv/bin/python", "~/yolo26/.venv/bin/python"]
        for ortam in ortamlar:
            if ortam and not os.getenv("TABELA_DENEME_ORTAM"):
                python = Path(ortam).expanduser()
                if os.access(python, os.X_OK):
                    os.environ["TABELA_DENEME_ORTAM"] = "1"
                    os.execl(str(python), str(python), __file__)
        messagebox.showerror("Tabela algılama", "Ultralytics bulunamadı. TABELA_PYTHON ile modelin Python ortamını seçin.")
        sys.exit(1)
    kok = tk.Tk()
    Deneme(kok)
    kok.mainloop()
