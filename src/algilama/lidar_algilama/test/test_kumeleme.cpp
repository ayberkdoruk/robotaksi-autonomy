#include <gtest/gtest.h>

#include "nesne/kumeleme.hpp"

TEST(Kumeleme, BosBulut)
{
  nesne::Bulut::Ptr bos(new nesne::Bulut);
  EXPECT_TRUE(nesne::kumele(bos, {}).empty());
}

TEST(Kumeleme, KomsulukSiraVeBoySinirlari)
{
  // 28 Kasım 2026 ikinci kayıt, +10 sn: zemin dışı buluttan iki kümenin noktaları.
  nesne::Bulut::Ptr bulut(new nesne::Bulut);
  bulut->emplace_back(-2.0085945f, -1.2846243f, -0.05454536f);
  bulut->emplace_back(-1.9900128f, -1.2532498f, -0.053791016f);
  bulut->emplace_back(-2.0015414f, -1.2875624f, 0.0f);
  bulut->emplace_back(-2.0119429f, -1.2686328f, 0.03259956f);
  bulut->emplace_back(-1.999698f, -1.276538f, 0.0f);
  bulut->emplace_back(-2.0309865f, 0.945391f, 0.1331918f);
  bulut->emplace_back(-2.0967107f, 1.0032258f, 0.15929192f);
  bulut->emplace_back(-2.0574422f, 0.9731226f, 0.1303433f);
  bulut->emplace_back(-2.0038292f, 0.93597907f, 0.20806313f);
  bulut->emplace_back(-1.9923279f, 0.95641184f, 0.20790452f);
  bulut->emplace_back(-2.1239705f, 1.0299551f, 0.16180798f);
  bulut->emplace_back(-2.0230348f, 1.000439f, 0.21239445f);
  bulut->emplace_back(-2.0390918f, 1.0767688f, 0.21707979f);
  bulut->emplace_back(-2.0528533f, 1.1538149f, 0.22176085f);

  nesne::KumeAyari a;
  a.min_nokta = 5;
  a.max_nokta = 9;
  using Kumeler = std::vector<std::vector<int>>;
  const std::vector<int> kucuk{0, 1, 2, 4, 3};
  const std::vector<int> buyuk{5, 7, 8, 9, 6, 11, 10, 12, 13};
  EXPECT_EQ(nesne::kumele(bulut, a), (Kumeler{kucuk, buyuk}));
  a.min_nokta = 6;
  EXPECT_EQ(nesne::kumele(bulut, a), Kumeler{buyuk});
  a.min_nokta = 5;
  a.max_nokta = 8;
  EXPECT_EQ(nesne::kumele(bulut, a), Kumeler{kucuk});

  // Daha dar eşikte ikinci kümenin son noktalarına ara komşularla ulaşılır.
  a.max_nokta = 9;
  a.yatay_tol = 0.08f;
  EXPECT_EQ(nesne::kumele(bulut, a), (Kumeler{kucuk, {5, 7, 8, 9, 11, 6, 12, 10, 13}}));
}
