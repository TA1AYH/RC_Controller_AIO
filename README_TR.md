# RC Controller AIO PPM/PCM BLE joystick

Bu ESP32-C3 firmware'i uyumlu bir vericinin GPIO4'e bağlı trainer çıkışını çözer ve kanalları BLE HID joystick olarak bilgisayara gönderir. Fiziksel Button 4 / GPIO5 seçici girişi `INPUT_PULLUP` ile çalışır: ON (GPIO5 LOW) PCM, OFF (GPIO5 HIGH) PPM seçer. Vericinin menüsündeki protokol ile bu seçiciyi eşleştirin. Seçici Button 4 olarak HID'e gönderilmez; diğer üç fiziksel tuş Button 1–3 olarak kalır. PPM, CH1–CH7'yi X, Y, Z, Rx, Ry, Rz ve Slider 1'e bağlar; PCM, mevcut PCM projesindeki sekiz kanal eşlemesini ve kalibrasyonunu kullanır.

## Proje dosyaları

- `platformio.ini` — PlatformIO, ESP32-C3, BLE HID v0.8.0 ve NimBLE-Arduino 2.6.0 bağımlılıkları
- `src/main.cpp` — PPM/PCM seçimi, BLE HID joystick, üç HID tuşu, buzzer durum bildirimleri ve pil ölçümü
- `src/pcm_decoder.h` — PCM1024 çerçeve, sembol ve ECC çözümü

## Eksen ve pin eşlemesi

PPM girişleri şu HID kullanımlarına bağlanır:

| Giriş | HID kontrolü |
|---|---|
| PPM 1 | X |
| PPM 2 | Y |
| PPM 3 | Z |
| PPM 4 | Rx |
| PPM 5 | Ry |
| PPM 6 | Rz |
| PPM 7 | Slider 1 |

Generic HID raporunda sekiz eksen açıktır; PPM modunda sekizinci eksen merkezde tutulur. PPM çözücü yedi kanallı çerçeveleri kabul eder ve CH1–CH7'yi tabloda gösterildiği sırayla raporlar; CH1–CH4 için uç kalibrasyonu uygulanır, CH5–CH7 doğrusal ölçeklenir. PPM modunda CH1→X ve CH2→Y kullanılır. PCM modunda X/Y çubuk eksenleri yer değiştirilir: CH2→X ve CH1→Y. PCM’de ayrıca CH4→Z, CH3→Rx (ters), CH6→Ry, CH5→Rz, CH8→Slider 1 ve CH7→Slider 2 kullanılır. GPIO21, GPIO20 ve GPIO6 Button 1–3 olarak raporlanır; GPIO5 / Button 4 sadece protokol seçicidir. MSFS cihaz eşleme ekranında eksen adları Windows sürücüsüne göre değişebilir; her kontrolü fiziksel olarak hareket ettirip uygun sim kontrolüne atayın.

PCM modunu seçerken veya sinyal zaman aşımına uğradığında kanallar kalibrasyon merkezlerine sıfırlanır (CH1=454, CH2=513, CH3–CH8=510); HID eksenleri merkezde kalır.

PPM için 1000 µs minimum, 1500 µs merkez ve 2000 µs maksimumdur. Kod 1000-2000 µs dışını kırpar; geçerli PPM çerçevesi 300 ms gelmezse yedi PPM ekseninin tamamı merkeze döner. Seçilen protokole ait sinyali GPIO4'e yalnızca güvenli 3,3 V lojik seviyede bağlayın. Negatif, 3,3 V üstü veya bilinmeyen seviyeleri doğrudan ESP32-C3'e bağlamayın; uygun buffer/seviye dönüştürücü kullanın ve ölçerek doğrulayın. PPM trainer çıkışının ham PCM1024 olmadığını göz önünde bulundurun; PCM modu için uygun PCM dijital çıkışı ve ortak GND gerekir.

PPM darbeleri önce 1000 µs = -32767, 1500 µs = 0 ve 2000 µs = 32767 olacak şekilde ölçeklenir. CH1–CH4 için `PPM_AXIS_CALIBRATION` içindeki ölçülen uçlar kullanılır: X -25427..28310, Y -25880..28310, Z -25754..26660 ve Rx -25628..28310. Ölçümlere göre PPM X merkezi yaklaşık 1518 µs, Y merkezi 1449 µs; PCM X merkezi CH2 için yaklaşık 513, Y merkezi CH1 için 454 olarak ayarlanmıştır. Gerçek merkezler cihazda tekrar doğrulanmalıdır. Merkezin iki tarafı ayrı ölçeklenir, sonuç -32767..32767 aralığına kırpılır ve Rx yönü ters çevrilir. CH5–CH7 doğrudan ölçeklenir; Y dönmesi ve kaydırıcı için ek kalibrasyon uygulanmaz.

`platformio.ini` içinde `-DPPM_DEBUG=1` olduğunda seri tanı çıktısı etkinleşir; ayarı değiştirdiyseniz firmware'i yeniden derleyip yükleyin. 115200 baud seri monitörde PPM modu `PPM:` sayaçlarını ve `CH=` kanal darbelerini, PCM modu ise `PCM:` kenar/senkron/frame sayaçlarını gösterir. PPM için `edges=0` GPIO4'te kenar algılanmadığını; PCM için `edges` artarken `sync=0` kalması beklenen senkron darbesinin görülmediğini gösterir. Seçici veya verici menüsü yanlış moddaysa çerçeveler çözülemez. `PPM_DEBUG=0` iken seri tanılama kapalıdır. `monitor_speed = 115200` yalnızca seri bağlantı hızını belirler.

| İşlev | ESP32-C3 GPIO | Bağlantı |
|---|---:|---|
| Trainer çıkışı | GPIO4 | Seçilen PPM veya PCM sinyali; giriş elektriksel seviyesini doğrulayın |
| Buzzer | GPIO2 | 3.3 V uyumlu aktif buzzer modülü |
| Pil voltajı | GPIO0 | 3S için uygun voltaj bölücünün orta noktası |
| Pil ölçüm kontrolü | GPIO7 | 2N7000 gate'i, 1k üzerinden |
| HID tuşları 1-3 | GPIO21, GPIO20, GPIO6 | Her tuş GPIO ile GND arasına |
| Mod seçici (Button 4) | GPIO5 | ON/LOW = PCM; OFF/HIGH = PPM |

Tüm girişler `INPUT_PULLUP` kullanır ve anahtar ON/basılı olduğunda GND'ye bağlanır; Button 4'ün durumu 25 ms debounce ile okunur. Button 4 başka bir HID butonu veya olay olarak raporlanmaz. GPIO20 ve GPIO21 kartta sırasıyla "RX" ve "TX" olarak da etiketlidir. Bu projede USB CDC seri bağlantısı kullanıldığından dijital giriş olarak kullanılabilirler; UART'ı ayrıca kullanacaksanız farklı GPIO'lar seçin.
`PPM_DEBUG=1` iken Button 1–3'ün debounce sonrası HID basma/bırakma olayları ve Button 4 mod değişimleri 115200 baud seri monitöre yazılır. Saniyede bir mod seçicinin ham/kararlı durumu ile GPIO7/GPIO9 değerleri yazdırılır. `raw=LOW` ON, `raw=HIGH` OFF anlamına gelir. GPIO7 pil ölçüm anahtarıdır; yaklaşık 50 ms HIGH olduğunda bu geçiş ayrıca seri porta yazılır. GPIO9 dahili pull-up/down olmadan giriş olarak okunur; bağlı değilse seviye kararsız olabilir.

GPIO2 bir strapping pinidir: buzzer devresinin güç açılışında veya reset sırasında bu pini LOW'a zorlamadığını ve kartın normal açıldığını doğrulayın. Buzzer BLE bağlanınca 2, bağlantı kopunca 3 kez; etkin BLE bağlantısı yokken de her 60 saniyede 1 kez kısa bip verir. Bu durum uyarısı HID kütüphanesinin bağlantı bayrağı yerine NimBLE sunucusundaki aktif bağlantı sayısını kullanır. GPIO2'ye doğrudan yalnızca 3.3 V uyumlu, GPIO'nun güvenli akım sınırları içindeki aktif buzzer bağlayın; daha yüksek akım isteyen buzzer için uygun bir sürücü transistörü kullanın.

Açılışta ve GPIO5 ile mod değiştirildiğinde buzzer seçilen modu yaklaşık 23 WPM hızında Morse koduyla çalar: PPM (`.--. .--. --`) veya PCM (`.--. -.-. --`). Hızlı mod değişimlerinde son seçilen mod bildirilir.

## Pil ölçümü

3S Li-ion pil için mevcut ölçüme göre bölme oranı yaklaşık 6,182:1'dir. GPIO0'a doğrudan pil voltajı uygulamayın. Önceki tek hücreli 100k/100k bölücü 3S için uygun değildir: 12,6 V'ta GPIO0'a 6,3 V uygular.

GPIO7 ile anahtarlanan bölücü için bağlantı düzeni aşağıdadır. Dirençleri ve MOSFET'leri 3S pil gerilimine, toleranslarına ve beklenen en yüksek gerilime uygun seçin; MOSFET'lerin gerilim sınırlarını ve bacak sırasını veri sayfalarından doğrulayın.

```text
Pil + ── P-kanal MOSFET source
         P-kanal MOSFET drain ── Rüst ──┬── GPIO0
                                        └── Ralt ── GND
P-kanal MOSFET gate ── 100k ── Pil +
          │
          └── 2N7000 drain
              2N7000 source ── GND
              2N7000 gate ── 1k ── GPIO7
                     │
                    100k
                     │
                    GND
Pil eksi ── ESP32 GND
```

Bu ölçüme göre Rüst/Ralt oranı yaklaşık 5,182 olmalıdır; gerçek dirençleri ve GPIO0 gerilimini multimetreyle doğrulayın. ESP32 beslemesi kapalıyken GPIO0'a gerilim uygulanması ters beslemeye yol açabilir; ölçüm devresini buna göre tasarlayın.

Önceki GPIO3 pil kontrol kablosunu GPIO7'ye taşıyın. Açılışta ve ardından her 60 saniyede GPIO7 HIGH yapılır, 50 ms beklendikten sonra GPIO0'dan 16 örnek alınır ve GPIO7 LOW yapılır. **10,5 V = %0**, **12,6 V = %100**; aradaki değerler doğrusal hesaplanıp 0–100 aralığında sınırlandırılır. Bu yaklaşık göstergedir; pil koruma veya güvenli deşarj kesmesi değildir ve hücre dengesini göstermez.

Verilen eşzamanlı ölçümler 11,740 V pil ve 1,899 V GPIO0 için voltaj, ADC okumasının `11740/1899` katı olarak hesaplanır. ADC okuması multimetreyle aynı olmayabilir; firmware yüklendikten sonra seri monitördeki `ADC` değerini ve eşzamanlı multimetre pil ölçümünü karşılaştırın. Gerekiyorsa `src/main.cpp` içindeki `BATTERY_CALIBRATION_ADC_MV` değerini seri monitördeki ADC değeriyle, `BATTERY_CALIBRATION_REFERENCE_MV` değerini o andaki multimetre pil ölçümüyle güncelleyin.

GPIO0 voltajını anahtarlanan devrede yalnızca ölçüm sırasında (GPIO7 HIGH iken) değerlendirin. Seri monitörde `Battery: ... mV, ...% (ADC: ... mV)` satırı hesaplanan pil voltajını, yüzdesini ve ADC okumasını gösterir. 11,740 V için gösterge yaklaşık %59'dur.

Yüzde, standart BLE Battery Service üzerinden sunulur. Bu cihaza özel GATT servisinde pil voltajı `7f4a9002-2b9b-4c72-91d2-8f25d492c0a0` karakteristiğinden okunabilir veya bildirimle alınabilir: **2 bayt, little-endian, milivolt**. `0xFFFF` henüz geçerli ölçüm olmadığını belirtir; ölçüm hatası seri porta yazılır ve son geçerli değer korunur. Windows'un voltajı göstermesi garanti değildir; bu karakteristiği okuyan bir BLE istemcisi gerekir.

## BLE/GATT ile joystick'in birlikte çalışması

### Windows oyun kumandası adı

Bluetooth adı ve özel GATT UUID'leri `joy.cpl` adını belirlemez. Windows bu kütüphanenin varsayılan `VID_E502&PID_BBAB` kimliğini kullanan cihazlar için ortak `OEMName` kaydı kullanabilir; bu kaydı değiştirince aynı VID/PID'li bütün kumandalar etkilenebilir. Aşağıdaki yapılandırma yapılmadığı sürece mevcut kimlik korunur ve farklı `joy.cpl` adları sağlanmaz.

Kullanıcının istediği ürün kimlikleri E-Sky 6ax6b için `0x7A01`, E-Sky 7ax5b için `0x7A02`, Flight Controller için `0x7A03`, RC Controller için `0x7A04` olarak hazırlanmıştır; bunlar **henüz etkin değildir**. Her projenin `platformio.ini` dosyasındaki `build_flags` altına `-DJOYSTICK_BLE_COMPANY_ID=0x....` ekleyerek kullanma yetkiniz bulunan Bluetooth SIG Company Identifier değerini belirtin. Gerekirse bu kimlik altında kullanmaya yetkili olduğunuz farklı bir PID'yi ayrıca `-DJOYSTICK_PRODUCT_ID=0x....` ile belirtebilirsiniz; PID tek başına kabul edilmez. İstenen PID'lerin tahsisi veya çakışmasızlığı doğrulanmış değildir. Rastgele veya başkasına ait değerler cihaz ve sürücü çakışmalarına yol açabilir. BLE kütüphanesi Generic modda VID kaynağını USB değil Bluetooth SIG olarak belirtir.

Her firmware'i ilgili karta yükleyin, eski Bluetooth kaydını kaldırıp yeniden eşleştirin. Windows cihaz yöneticisindeki donanım kimliğini kontrol edin; ardından kayıt defterini yedekleyip yalnızca bu kimliğe ait `HKEY_CURRENT_USER\System\CurrentControlSet\Control\MediaProperties\PrivateProperties\Joystick\OEM\VID_XXXX&PID_YYYY` anahtarındaki `OEMName` değerini istediğiniz joystick adına ayarlayın. Anahtar yoksa veya eşleşmiyorsa başka cihazların kayıtlarını değiştirmeyin. `joy.cpl` yeniden açılması veya oturumun yeniden başlatılması gerekebilir. Bu işlem Windows ve gerçek donanımda doğrulanmamıştır; simülatör atamaları ve Windows kalibrasyonu yeniden yapılabilir. Standart HID UUID'leri değiştirilmez.

Bu kart ESP32-BLE-Gamepad'in **Generic HID** joystick raporunu kullanır. Pil voltajı GATT servisi HID ile aynı NimBLE sunucusunda çalışır; servis UUID'si scan response'a eklenir. Windows BLE servis önbelleği eski kalırsa cihazı kaldırıp yeniden eşleştirin.

## Firmware yükleme

1. VS Code'a PlatformIO eklentisini kurup `RC_Controller_AIO` klasörünü açın.
2. ESP32-C3 SuperMini'yi USB ile bağlayın; `esp32c3` ortamını derleyip karta yükleyin.
3. Eski Bluetooth kaydını kaldırıp Windows Bluetooth ayarlarından **RC Controller** cihazını eşleştirin. Üç firmware aynı adı kullandığından birden fazla kartı ayırt etmek zor olabilir; kartları tek tek eşleştirip cihaz adreslerini kontrol edin.
4. Vericide PPM seçiliyken GPIO5 seçicisini OFF, PCM seçiliyken ON konumuna alın. GPIO4'teki trainer sinyalini ve seçilen moda ait seri tanı sayaçlarını doğrulayın; MSFS Kontroller ekranında eksenleri ve GPIO21/GPIO20/GPIO6 üzerindeki üç HID tuşunu eşleyin.

## API dayanağı ve doğrulama durumu

- ESP32-BLE-Gamepad v0.8.0 Generic modu `setAxes(x,y,z,rx,ry,rz,s1,s2)` ile 8 alan tanımlar ve `setWhichAxes()` ile seçilebilir. Bu firmware PPM'de ilk yedi ekseni kullanır, PCM'de sekiz eksenin tamamını raporlar. PlatformIO bağımlılığı v0.8.0 git etiketine sabitlenmiştir.
- Pil voltajı servisi HID ile aynı NimBLE sunucusunu kullanır. Gerçek donanımda bağlantı ve pil ölçümü doğrulanmalıdır.
