#include "nesne/kumeleme.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace nesne
{

std::vector<std::vector<int>> kumele(const Bulut::ConstPtr & bulut, const KumeAyari & a)
{
  std::vector<std::vector<int>> kumeler;
  const int n = static_cast<int>(bulut->size());
  if (n == 0) {
    return kumeler;
  }

  // Yatay eşik bir hücreyi aşmaz. Float farkın yuvarlanması için bir adım pay bırak.
  const double boy = std::nextafter(a.yatay_tol, std::numeric_limits<float>::infinity());
  const auto hucre = [boy](double x) {return static_cast<int>(std::floor(x / boy));};
  int xmin = hucre((*bulut)[0].x), xmax = xmin;
  int ymin = hucre((*bulut)[0].y), ymax = ymin;
  for (const auto & p : *bulut) {
    const int x = hucre(p.x), y = hucre(p.y);
    xmin = std::min(xmin, x);
    xmax = std::max(xmax, x);
    ymin = std::min(ymin, y);
    ymax = std::max(ymax, y);
  }
  // Birer boş kenarla 3x3 komşuluğun tamamı ızgarada kalır.
  const int genislik = xmax - xmin + 3;
  std::vector<int> ilk(genislik * (ymax - ymin + 3), -1);
  std::vector<int> yer(n), sonraki(n);
  constexpr int ISLENDI = -2;
  for (int i = n - 1; i >= 0; --i) {
    const auto & p = (*bulut)[i];
    yer[i] = (hucre(p.y) - ymin + 1) * genislik + hucre(p.x) - xmin + 1;
    sonraki[i] = ilk[yer[i]];
    ilk[yer[i]] = i;
  }

  std::vector<std::pair<float, int>> komsular;
  std::vector<int> kume;
  const float yatay_kare = a.yatay_tol * a.yatay_tol;

  for (int baslangic = 0; baslangic < n; ++baslangic) {
    if (sonraki[baslangic] == ISLENDI) {
      continue;
    }
    // Hücre listesi artan indeks sırasındadır: ilk işlenmemiş nokta listenin başıdır.
    ilk[yer[baslangic]] = sonraki[baslangic];
    sonraki[baslangic] = ISLENDI;
    kume.clear();
    kume.push_back(baslangic);

    // "kume" listesi aynı zamanda kuyruk: sırayla her noktanın komşularına bak
    for (size_t i = 0; i < kume.size(); ++i) {
      const Nokta & p = (*bulut)[kume[i]];
      const float r = std::sqrt(p.x * p.x + p.y * p.y);
      const float dikey_tol = a.dikey_taban + a.dikey_artis * r;
      const float yaricap = std::sqrt(yatay_kare + dikey_tol * dikey_tol);
      komsular.clear();
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          int * bag = &ilk[yer[kume[i]] + dy * genislik + dx];
          while (*bag >= 0) {
            const int k = *bag;
            const Nokta & q = (*bulut)[k];
            const float x = q.x - p.x, y = q.y - p.y, z = q.z - p.z;
            const float yatay = x * x + y * y, uzaklik = yatay + z * z;
            // Eski FLANN aramasının açık küre sınırını da koru.
            if (yatay <= yatay_kare && std::fabs(z) <= dikey_tol && uzaklik < yaricap * yaricap) {
              komsular.emplace_back(uzaklik, k);
              *bag = sonraki[k];  // bulunanı listeden çıkar, tekrar taranmasın
              sonraki[k] = ISLENDI;
            } else {
              bag = &sonraki[k];
            }
          }
        }
      }
      // Yalnız yeni komşuları eskisi gibi önce uzaklığa, sonra indekse göre sırala.
      std::sort(komsular.begin(), komsular.end());
      for (const auto & komsu : komsular) {
        kume.push_back(komsu.second);
      }
    }

    const int boy = static_cast<int>(kume.size());
    if (boy >= a.min_nokta && boy <= a.max_nokta) {
      kumeler.push_back(kume);
    }
  }
  return kumeler;
}

}  // namespace nesne
