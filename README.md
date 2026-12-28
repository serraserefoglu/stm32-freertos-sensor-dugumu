# STM32 FreeRTOS Sensör Düğümü

STM32F767 (NUCLEO-F767ZI) üzerinde FreeRTOS ile çalışan bir sensör düğümü. MPU6050'yi 1 kHz'de örnekler, tamamlayıcı filtreyle eğimi (roll/pitch) hesaplar ve sonucu Ethernet üzerinden MQTT ile yayınlar. Görevleri bir denetleyici görev izler ve bağımsız watchdog'u (IWDG) yalnızca bütün görevler sağlıklıysa besler.

Uygulama, [stm32-guvenli-bootloader](https://github.com/serraserefoglu/stm32-guvenli-bootloader) üzerinde, imzalı olarak çalışır. Güncelleme isteği MQTT'den gelir, yeni sürüm ağdan yüklenir ve uygulama ancak bütün görevleri sağlıklı çalışınca kendi sürümünü onaylar.

## Donanım

| Parça | Bağlantı |
|---|---|
| NUCLEO-F767ZI | Sistem saati 96 MHz |
| MPU6050 | I2C1: PB8 (SCL), PB9 (SDA), 400 kHz |
| Ethernet | Dahili RMII + LAN8742, statik IP 192.168.2.200 |
| Ölçüm pini | PF13 (Arduino D7): her örneklemede yükselir, mantık analizörü için |
| UART | USART3 (ST-LINK sanal COM), 115200 baud |

## Mimari

```
 ornekGorevi (1 kHz)  --kuyruk(16)-->  islemeGorevi  --> roll / pitch
   I2C DMA + notify                    tamamlayıcı filtre        |
                                                                 v
 uartGorevi (1 sn durum satırı)                       agGorevi: LwIP + MQTT
                                                      sensor/egim  (10 Hz yayın)
                                                      sensor/komut (abonelik)

 denetleyici: 4 görevden hayat biti bekler --> hepsi geldiyse IWDG beslenir
```

| Görev | Öncelik | Stack (word) | Görev |
|---|---|---|---|
| ornekGorevi | Realtime | 256 | `vTaskDelayUntil` ile 1 ms periyot, 14 bayt MPU6050 okuma (DMA) |
| denetleyici | High | 512 | `osEventFlagsWait(WaitAll, 2000 ms)`, IWDG besleme, geç onay |
| islemeGorevi | AboveNormal | 512 | Kuyruktan okur, tamamlayıcı filtre (0.98 / 0.02, dt = 1 ms) |
| agGorevi | Normal | 1024 | `MX_LWIP_Process`, MQTT bağlantı/yeniden bağlanma, yayın |
| uartGorevi | Normal | 512 | Saniyede bir durum satırı, 10 sn'de bir görev ve CPU tablosu |
| ledGorevi | Normal | 256 | LwIP başlatma, LED |

### Tasarım kararları

- **Kuyruk zaman aşımı 0.** Örnekleme görevi hiçbir zaman beklemez; kuyruk doluysa örnek atılır ve `kacanOrnek` sayılır. Gerçek zamanlı görev, yavaş bir tüketici yüzünden periyodunu kaçırmaz.
- **I2C DMA + task notification.** Görev okuma sırasında uyur, DMA bitince kesme onu `vTaskNotifyGiveFromISR` ile uyandırır. Polling'e göre CPU yükü yarıdan fazla düştü (aşağıdaki ölçümler).
- **Tek LwIP görevi.** CubeMX LwIP'yi `NO_SYS=1` (RTOS'suz) üretti. LwIP thread-safe olmadığı için bütün ağ işleri (`MX_LWIP_Process`, MQTT) tek bir görevde yapılır.
- **Denetleyici + olay bayrakları.** Her görev döngüsünde kendi bitini set eder. Örnekleme biti yalnızca I2C okuma başarılıysa set edilir. Bir görev takılırsa watchdog beslenmez ve kart resetlenir.
- **Geç onay.** Uygulama sürümünü `main`'de değil, denetleyicinin ilk başarılı kontrolünde onaylar (RTC BKP1R). Görevlerden biri takılan yeni bir sürüm onay alamaz; bootloader 3 denemeden sonra eski sürüme döner. Onay MQTT bağlantısına bağlı değildir, broker kapalı diye eski sürüme dönülmez.
- **I2C hat kurtarma.** Açılışta SDA düşük kalmışsa (sensör bir okumanın ortasında resetlendiyse) SCL'ye en fazla 9 darbe verilir.

## Ölçümler

Bütün ölçümler kartta, MQTT yayını açıkken yapıldı.

**Örnekleme zamanlaması** (PulseView, PF13, 4 MHz örnekleme):

| | Değer |
|---|---|
| Periyot | 1000 µs |
| Periyot sapması | < 0.25 µs (ölçüm çözünürlüğü) |
| Okuma süresi, polling | 416 µs |
| Okuma süresi, DMA (başlatma + kesme + uyanma dahil) | ~518 µs |

**CPU yükü** (FreeRTOS run-time stats, TIM2 100 kHz sayaç; yük = 100 − IDLE):

| | Polling | DMA |
|---|---|---|
| Toplam CPU yükü | %61 | %27 |
| ornekGorevi | %47 | %7 |
| islemeGorevi | %7 | %7 |
| agGorevi | %4 | %6 |

**Bellek:**

| Görev | Stack | Hiç kullanılmamış (high water mark) |
|---|---|---|
| ornekGorevi | 256 | 132 |
| ledGorevi | 256 | 154 |
| uartGorevi | 512 | 329 |
| denetleyici | 512 | 387 |
| islemeGorevi | 512 | 424 |
| agGorevi | 1024 | 793 |

FreeRTOS heap: 64 KB, en az boş kalan 51 472 bayt (~13 KB kullanım).

**Kaçan örnek:** tüketici görev kapalıyken saniyede ~1000, normal çalışmada 0.

## Testler

| Test | Nasıl | Sonuç |
|---|---|---|
| Görev kilitlenmesi | USER düğmesi islemeGorevi'ni sonsuz döngüye sokar | `eksik gorev! gelenler=0xD` → IWDG reset → temiz açılış |
| Broker kopması | Mosquitto kapatılıp açılır | Kart 2 sn aralıkla yeniden bağlanır |
| Ağdan güncelleme | `mosquitto_pub -t sensor/komut -m guncelle`, sonra `gonder.py` | Bootloader güncelleme moduna girer, yeni sürüm boş yuvaya yazılır, `Deneme 1/3` → `Onay verildi` |
| Onaylı açılış | Güncellemeden sonra RESET | Deneme olmadan doğrudan onaylı sürüme atlar |
| I2C hat kurtarma | Okuma sırasında art arda RESET | Her açılışta WHO_AM_I okunuyor |

### MQTT

```
# yayını izle
mosquitto_sub -h 192.168.2.1 -t "sensor/#" -v
# örnek mesaj
sensor/egim {"roll":7.0,"pitch":34.4}

# güncelleme modu iste
mosquitto_pub -h 192.168.2.1 -t "sensor/komut" -m "guncelle"
```

Broker PC'de (192.168.2.1:1883) çalışır. `mosquitto.conf` içinde `listener 1883` ve `allow_anonymous true` olmalıdır.

## Derleme

- STM32CubeIDE, proje: `firmware/FREERTOS_SENSOR`
- Yapılandırmalar: `YUVA_A` (0x08020000) ve `YUVA_B` (0x08080000)
- Post-build adımı, bootloader reposundaki `araclar/kimlik_yaz.py` ile kimlik kartını (sürüm, boyut, CRC-32, Ed25519 imza) yazar. Bu yüzden iki repo yan yana klonlanmış olmalıdır. İmza anahtarı yalnızca bootloader reposunda, git dışında durur.
- `printf` ile float için linker'a `-u _printf_float` eklenmiştir.

## Bilinen sınırlar

- Roll/pitch için sensör kalibrasyonu yok; düz zeminde birkaç derece sapma var.
- Ping cevabı ~500 bayta kadar çalışıyor, 1000 bayt cevapsız kalıyor. Büyük olasılıkla LwIP `MEM_SIZE` küçük; artırılmadı.
- MQTT kimlik doğrulaması ve TLS yok (yerel test ağı).
