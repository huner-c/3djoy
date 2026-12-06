# joy3d — Fütüristik 3D Switch Pro Gyro Görselleştirici

Windows üzerinde çalışan, Nintendo Switch Input modundaki bir gamepadi (örneğin **MOJHON Storm** — 2.4GHz USB alıcı veya USB-C kablo bağlantısı) doğrudan Windows HID üzerinden okuyup eldeki hareketleri gerçek zamanlı olarak fütüristik bir 3D sahnede gösteren Rust masaüstü uygulaması.

## Gereksinimler

- Windows 10 / 11
- Güncel Rust araç zinciri (`rustc` + `cargo`, `x86_64-pc-windows-msvc`)
- Harici CMake veya ek DLL kurulumu gerekmez (`hidapi` `windows-native` arka ucu kullanılır).

## Derleme ve Çalıştırma

Doğrudan release modunda çalıştırmak için:

```powershell
cargo run --release
```

Veya sadece release ikili dosyasını derlemek için:

```powershell
cargo build --release
.\target\release\joy3d.exe
```

### Özel VID / PID, Gyro Ölçeği ve Tanı Modu

Varsayılan olarak Nintendo Switch Pro Controller kimliği (`VID=0x057E`, `PID=0x2009`) aranır. Bu cihaz bulunamazsa bağlı HID oyun kumandalarının `VID`, `PID` ve ürün adları konsola yazdırılır. Farklı bir cihaz kimliği, jiroskop hassasiyet çarpanı veya saniyelik tanı çıktısı için:

```powershell
cargo run --release -- --vid 0x057E --pid 0x2009 --gyro-scale 1.0 --debug
```

- `--gyro-scale <f32>`: Jiroskop hassasiyet çarpanı (varsayılan `1.0`).
- `--debug`: Saniyede bir konsola paket hızı (`pkt/s`), kare tekrar durumu (`unique`/`dup`), ivmeölçer büyüklüğü/eğimi ve Madgwick çıktı açılarını yazdırır.

## Klavye Kısayolları

| Tuş | İşlev |
| --- | --- |
| `Space` veya `R` | Kolun mevcut duruşunu nötr/ileri yön olarak sıfırlar (recenter) |
| `C` | ~1 saniyelik durağan jiroskop bias kalibrasyonu başlatır (kolu düz bir yüzeye bırakın) |
| `M` | Ekran bakış yönünü 180° ters çevirir (ayna modu) |

## Windows & Steam Input Uyarısı

Windows'ta **Steam** arka planda açıksa, Steam Input Nintendo Switch Pro Controller HID cihazını devralabilir ve uygulamanın IMU verilerini almasını engelleyebilir. Kol bağlı olduğu halde uygulama veri okuyamazsa:

1. Steam'i tamamen kapatın **veya**
2. Steam Ayarları → Kontrolcü bölümünden *Switch Pro Yapılandırma Desteği*'ni devre dışı bırakın.

## Eksen Eşleme Notu

Kolunuzun fiziksel hareketi ile 3D sahnedeki yönelim arasında eksen veya işaret farkı görürseniz, [`src/imu.rs`](src/imu.rs) içindeki `map_switch_imu_to_bevy` fonksiyonunu tek noktadan kolayca düzenleyebilirsiniz.
