# İki eksenli joystick ve isteğe bağlı eklem modları

Windows masaüstündeki **ROS 2 Robot Arm - 3 Terminals** kısayolunu açın.
Kısayolu oluşturmak veya önceki sürümünü güncellemek için WSL içinde çalışma dizininden
`python3 scripts/create_windows_launcher.py --three-terminals` çalıştırın.
Bu görünüm Windows Terminal kullanır. İsterseniz WSL terminalinden
`bash scripts/armctl.sh console --windows-com COM3 --modes` ile de açabilirsiniz.
Mevcut **ROS 2 Robot Arm** kısayolu tek terminal akışını korur.
İki kısayol da X ekseni `joint_1` taban dönüşüne, Y ekseni `joint_2`
omuz hareketine bağlı olarak açılır. Üç terminalli kısayol Mod 1 ile başlar
ve üçüncü terminalden eklem çifti değiştirilebilir. Eksenleri ayrı ayrı
veya birlikte kullanabilirsiniz. İki kısayoldan yalnızca birini aynı anda açın.

- **1 · STM32 COM3** canlı X/Y, deadman durumu, bağlantı durumu ve son seri
  günlüklerini gösterir. Geçerli fiziksel veri yokken eksenler boş gösterilir.
- **2 · ROS 2 ve Gazebo** kontrolcüleri, güvenlik durumunu, altı gerçek
  eklem açısını derece cinsinden ve son simülasyon günlüklerini gösterir.
- **3 · RViz2 ve Operatör** seçili eklemleri, açıları, girişleri, bağlantıyı
  ve tuşları gösterir. Gazebo arka planda çalışır. RViz2'nin render hedefi
  15 FPS'dir. Varsayılan oturumda ayrı kontrol paneli açılmaz.

İlk iki terminal aynı oturumun telemetrisini okur. Üçüncü terminal tek seri
aktarımını, simülasyonu ve RViz2'yi yönetir. Telemetri saniyede en çok dört
kez yenilenir.

## Temel iki eksenli kullanım

Joysticki ortalayın ve deadman’i bırakın. Joystick ortadayken deadman’e
basın, sonra yalnızca X veya Y eksenini hareket ettirin. Çubuğu çapraza
iterseniz iki hedef aynı yörüngede gönderilir. Deadman bırakıldığında eklem hareketi kesilir. Güncel geri bildirim varsa
son 50 ms’lik hareket komutunun yerine ölçülen açıyı koruyan tek bir 20 ms’lik
komut gönderilebilir. Geri bildirim güncel değilse son komut tamamlanabilir.

## İsteğe bağlı eklem seçimleri

Üç terminalli kısayolda doğrudan aşağıdaki çiftleri seçebilirsiniz.

| Tuş | X ekseni | Y ekseni |
| --- | --- | --- |
| 1 | `joint_1` | `joint_2` |
| 2 | `joint_3` | `joint_4` |
| 3 | `joint_5` | `joint_6` |

Çift seçmek için üçüncü terminalde **1**, **2** veya **3** tuşuna basın.
RViz2’nin ana penceresi odaktayken **F6**, **F7** ve **F8** aynı çiftleri
sırasıyla seçer. RViz2 tuşu kendi penceresinde işler ve terminaldeki
**1**, **2**, **3** ile aynı ROS mod servisini çağırır. Dizüstü
klavyesinde standart F tuşu işlevini kullanın. Sonuçlar oturumun
`rviz.log` dosyasında görülebilir.
Önceki panel çalışması korunmuştur ve yalnızca
`console --windows-com COM3 --modes --panel` açıkça istendiğinde açılır.
Paneldeki çift düğmeleri de aynı seçimleri yapar. Tek eklem seçmek için
tablodaki
`joint_1`–`joint_6` düğmelerinden birine tıklayın. Tek seçimde hareketi
X ekseni verir. Paneldeki **Ölçülen** sütunu simülasyon geri bildirimini,
**Kontrolcü hedefi** sütunu o anda izlenen referansı gösterir.
Silindirik uç bağlantısının kendi ekseni etrafındaki dönüşünü görmek zor
olduğunda `joint_6` satırındaki açıyı izleyin.

Seçim değiştiğinde önceki sınırlı hareketin süresinin dolması beklenir.
Deadman düğmesini bırakıp joysticki ortaya getirin. Joystick ortadayken
deadman düğmesine yeniden basın ve ekseni hareket ettirin. Bir önceki
basış, joystick eğikken bırakma veya joystick eğikken ilk basış yeni
seçimi etkinleştirmez.

### Elle adım ve sıfıra dönüş

**−5°** ve **+5°**, seçili tek eklemde sınır içinde bir adım ister.
**Sıfıra dön**, altı eklem için sıfır açılı bir yörünge ister. İki işlem
için de önce joysticki ortalayın, deadman’i bırakıp ortadayken yeniden
basın. Düğmeye tıkladıktan sonra deadman’i basılı ve iki ekseni ortada
tutun. Hareket sırasında joystick komutları bekletilir. Deadman’i
bırakmak, ekseni oynatmak, veri kaybı veya **Durdur** işlemi hareketi
iptal eder. Hareket sonunda yeni joystick komutu için tekrar bırakma
ve basma gerekir. Sıfıra dönüş kullanıcı isteğiyle başlar.

Bağlantı kesilirse joystick komutları durur. Seri bağlantının geri gelmesi
hareketi geri getirmez. Deadman düğmesini bırakıp joysticki ortalayın ve
üçüncü terminalde **R** ile açık yeniden kurma isteği gönderin. Taze bırakma
doğrulandıktan sonra joystick ortadayken yeniden basın. **D** tanılama
komutlarını ve günlükleri, **Q** veya **Ctrl+C** temiz kapanışı sağlar.
STM32 yeniden başlamış ve sıra numarasını sıfırlamışsa oturumu yeniden
başlatın.

Ağ bağlantısı olmadan yerel COM3, Gazebo ve RViz2 kullanılabilir. Cihaz
olmadan headless kullanım için `bash scripts/armctl.sh start --headless --modes`
komutunu kullanabilirsiniz. `--modes` kaldırıldığında X/Y taban ve omuza
sabitlenir. Bu durumda ROS `/joy` kaynağı
kullanılır ve çift seçili durumda mod `ros2 param set /sim_joystick mode 2`
gibi standart parametre komutuyla değiştirilir. Panel ve mod tuşları
üç terminalli konsolda bulunur. Önceki fiziksel kabul komutu
`bash scripts/armctl.sh accept --windows-com COM3` tek eklemli prosedürü korur.

## Doğrulama

### Varsayılan iki eksenli fiziksel kabul

2 Aralık 2026’da üç terminalli Windows kısayolunun önceki sürümüyle sabit eklem çifti
başlatıldı. Fiziksel STM32 joystick verisi Windows COM3 aktarımından
alındı. ROS joystick mesajları, kontrolcüye yayımlanan yörüngeler ve
Gazebo eklem konumu geri bildirimi karşılaştırıldı.

| Hareket | Ölçülen joystick X / Y | Yeni yörünge hedefi | Ölçülen açı değişimi |
| --- | --- | --- | --- |
| Sağ | +0,999 / 0 | `joint_1` | `joint_1` +3,00° |
| Sol | −0,997 / 0 | `joint_1` | `joint_1` −3,05° |
| Yukarı | 0 / −0,998 | `joint_2` | `joint_2` −3,04° |
| Aşağı | 0 / +1,000 | `joint_2` | `joint_2` +3,05° |
| Çapraz | +1,000 / −0,997 | Aynı yörüngede `joint_1` ve `joint_2` | `joint_1` +3,02°, `joint_2` −3,56° |

Açılar, her adımın başlangıcı ile kabul ölçümü arasındaki farktır.
Aşağı adımında tabana yeni hedef gönderilmedi ve taban geri bildirimi
0,41° değişti. Deadman bırakılıp joystick ortalandıktan sonra 0,8 saniye
arayla alınan iki örnekte komut sayısı ve iki eklemin açısı sabit kaldı.
Oturum temiz kapandı.

Yerel ölçüm kayıtları `log/joint-operator/base-shoulder-physical.log` ve
`log/joint-operator/base-shoulder-release.log` dosyalarındadır. Ayrı bir
çevrimdışı denemede başsız Gazebo yalnızca döngü arayüzüyle başlatıldı,
kontrolcüler etkinleşti ve oturum temiz kapandı. Beş ROS paketi derlendi,
19 yapısal test ve `robot_arm_bringup` paketinin 5 `colcon` testi geçti.
Bu kabul oturumu ilk iki eklemi kapsar. Sonraki altı eklem ölçümleri ve
COM3 gözlem süresi [mühendislik raporunda](engineering_audit.md#physical-device-evidence)
kayıtlıdır. Uzun süreli COM3 kararlılığı açık kalır. Bu ilk çalışmada bağlantı kaybı
ve açık yeniden kurma otomatik PTY regresyonunda sınandı.

### Eklem çifti regresyonu ve panel testi

Paired STM32 regresyonu her çiftin iki eksenini tek `JointTrajectory` içinde
gönderir ve altı eklemin her biri için her iki yöndeki Gazebo geri bildirimini
ölçer. Mod geçişindeki deadman kilidini, pozitif yazılım sınırından geri
dönüşü, PTY bağlantısının kaybını ve açık yeniden kurma sırasını da sınar.

Paneldeki **Fiziksel testi başlat** komutunu eklemler sınırlardan uzaktayken
kullanın. Panel altı tek eklemi sırayla sınar. Her adımda canlı joystick
verisi, yayımlanan yörünge ve
ölçülen hareket eşleştirilir. Sonuçlar oturum dizinindeki
`panel-acceptance.jsonl` dosyasındadır.

### Yerel WSL2 sunum provası

2 Aralık 2026’da Ubuntu 22.04, ROS 2 Humble ve Gazebo Fortress 6.18.0 ile
yerel prova yapıldı. URDF doğrulandı. İki simülasyon kontrolcüsü etkinleşti,
altı eklemden geri bildirim geldi ve RViz2 açıldı. Fiziksel STM32 ile panelde
altı eklem sırayla tek başına seçildi. Aşağıdaki değerler X ekseni sağa
itildiğinde başlangıçtan kabul örneğine kadar ölçülen Gazebo açı farklarıdır.

| Eklem | Ölçülen fark |
| --- | ---: |
| `joint_1` | +4,74° |
| `joint_2` | +4,98° |
| `joint_3` | +4,70° |
| `joint_4` | +4,09° |
| `joint_5` | +4,18° |
| `joint_6` | +4,41° |

İlk açılışta Windows COM3’ü açtı ancak üç denemede de hiç veri gelmedi.
USB yeniden takıldığında veri akışı başladı. Kalıcı neden doğrulanmadı.
Altı eklem ölçümünden sonra deadman bırakıldığında yeni yörünge gelmedi.
Joystick ortadayken yalnızca yerel aktarım kısa süreli durduruldu.
Watchdog bağlantıyı kilitledi ve aktarım geri geldiğinde yörünge sayacı
740’ta kaldı. Açık yeniden kurma isteğinden sonra sistem güncel bırakılmış
örneği aldı ve yeni deadman basışını bekledi. Yeni basış ve sola doğru X
girişiyle `joint_6` +45,28°’den +29,61°’ye geldi. Son bırakışta yörünge
sayacı 808’de kaldı ve ölçülen açı değişmedi.

## Sunum akışı

Sunum yerel Ubuntu WSL2 üzerinde çalışır. Kurulu ortamda Oracle VM veya
ağ bağlantısı gerekmez. Provadan önce proje dizininde
`bash scripts/armctl.sh doctor` komutuyla yerel kurulumu kontrol edin.

1. STM32’ye USB gücü vermeden önce çubuğu ortalayın ve deadman’i bırakın.
   USB’yi Windows’a takarken ve kart açılırken çubuğu oynatmayın. COM3
   göründüğünde **ROS 2 Robot Arm - 3 Terminals** kısayolunu açın.
   Üç terminal otomatik açılır. Mod seçimlerini RViz2’den yapabildiğiniz için
   sunum boyunca yalnızca RViz2’yi ve gerektiğinde operatör terminalini
   öne getirmeniz yeterlidir.
2. Birinci terminalde X/Y, bağlantı ve deadman’i, ikinci terminalde altı
   eklem açısını gösterin. RViz2’de **Move Camera** ile modeli döndürün.
3. RViz2 odaktayken F6, F7 ve F8 ile çiftleri seçin. Her geçişte ortada yeni
   deadman basışı yaparak her iki eksenin etkisini gösterin.
4. Son harekette deadman’i bırakın ve komutların durduğunu gösterin. Sunumu
   bitirirken üçüncü terminalde **Q** ile kapatın.
5. Kaynakları göstermek için **ROS 2 Robot Arm - Kaynak Dosyalar** kısayolunu
   kullanın. Aynı kısayolu `python3 scripts/create_windows_launcher.py
   --source-files` komutuyla oluşturabilirsiniz.

Kurulu ortam çevrimdışı kullanılabilir. COM3 kesintisi olursa güvenlik
kilidini koruyun ve yukarıdaki açık yeniden kurma adımlarını izleyin.
Çalışma sırasında görülen aralıklı Windows COM3 okuma iptalinin
(`0x800703E3`) nedeni açık kalıyor.
COM3 açıldığı hâlde `relay.log` art arda `after 0 received bytes`
bildirirse, çubuk ortada ve deadman bırakılmışken USB’yi çıkarıp geri takın.
Ardından yeni bir oturum açın. Çubuğu eğik tutarak güç vermek, COM3 görünse
bile açılış kalibrasyonunu geçersiz kılabilir. Böyle bir durumda COM3’ü
yeniden açmak tek başına kartın kalibrasyonunu yenilemez.
[COM3 ölçümleri](engineering_audit.md#com3-startup-bench-check)

Tek terminalde taban ve omuzu göstermek için **ROS 2 Robot Arm**
kısayolunu kullanın. STM32 kullanılamıyorsa fiziksel hareket gösterimini
erteleyip yerel modeli ve kamerayı tek terminalden açabilirsiniz.

```bash
bash scripts/armctl.sh start
```

Bu yedek akış başsız Gazebo ve RViz2’yi açar. Terminalde **Ctrl+C** ile
kapatın. Her akışı açmadan önce önceki oturumu kapatın.
