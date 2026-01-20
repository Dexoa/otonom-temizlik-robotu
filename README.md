ROS Otonom Temizlik Robotu (TurtleBot3)
Bu proje, ROS Noetic üzerinde çalışan, TurtleBot3 (Waffle Pi) robotunu kullanarak kapalı alanlarda (ev/ofis) otonom temizlik yapan bir simülasyon yazılımıdır.

Robot, haritalandırılmış bir ortamda AMCL ile konumunu bulur, Zigzag algoritması ile alanı tarar ve duvar arkası kontrolü (Ray Tracing) sayesinde yan odalara geçmeye çalışmadan sadece bulunduğu odayı temizler


Akıllı Alan Tarama: Robot, bulunduğu konumu merkez alarak 4x4 metrelik (ayarlanabilir) bir alanı sanal olarak böler ve zigzag çizerek tarar.

Duvar Arkası Kontrolü (Ray Casting): Robot, gitmek istediği hedef nokta ile kendisi arasında bir duvar olup olmadığını matematiksel olarak hesaplar. Eğer hedef nokta duvarın arkasındaysa (diğer odadaysa), oraya gitmeyi reddeder.

Sonsuz Döngü: Temizlik bittiğinde robot durmaz, başa döner ve temizliğe kesintisiz devam eder.

Engel Algılama: Hedef nokta bir eşyanın (masa, sandalye) üzerindeyse veya robotun sığamayacağı kadar dar bir yerdeyse, robot o noktayı otomatik olarak atlar.

AMCL Entegrasyonu: Robotun haritadaki konumu sürekli güncel tutulur.


Terminale şu komutları girerek TurtleBot3 simülasyon ve navigasyon paketlerini yükleyin:

sudo apt-get update
sudo apt-get install ros-noetic-turtlebot3*
sudo apt-get install ros-noetic-navigation
sudo apt-get install ros-noetic-move-base
sudo apt-get install python3-numpy

Nasıl Çalıştırılır?

3 ayrı terminal açın:

1 =  roslaunch turtlebot3_gazebo turtlebot3_house.launch
2 = roslaunch turtlebot3_navigation turtlebot3_navigation.launch map_file:=$HOME/catkin_ws/src/but_proje/maps/evim_haritasi.yaml
3 =python3 ~/catkin_ws/src/but_proje/scripts/cleaner.py


Kod Mantığı
Kodun çalışma prensibi şu şekildedir:

Konum Alma: Robot amcl_pose topic'ini dinleyerek haritadaki (X, Y) koordinatını öğrenir.

Alan Oluşturma: Robotun merkezde olduğu kare şeklinde bir tarama alanı belirlenir.

Nokta Kontrolü: Zigzag algoritması bir sonraki hedef noktayı (X, Y) belirler. Kod şu kontrolleri yapar:

Bu nokta haritada boş mu? (Siyah/Gri alan mı?)

Bu nokta ile robot arasında duvar var mı? (Burası yan oda mı?)

Hareket: Eğer nokta uygunsa, move_base sunucusuna hedef olarak gönderilir.

Döngü: Robot 4x4'lük alanı bitirince tekrar başlangıç noktasına (veya o anki konumuna göre yeni alana) göre döngüyü sıfırlar.


Sık Karşılaşılan Uyarılar
Terminalde şu uyarıları görebilirsiniz, bunlar hata değildir, simülasyonun doğası gereğidir:

[WARN] TF_REPEATED_DATA ignoring data with redundant timestamp... (Simülasyon saati ile bilgisayar saati arasındaki milisaniyelik farklardan kaynaklanır. Görmezden gelin.)

[WARN] Clearing costmaps... (Robot bir yere sıkıştığında veya gidemediğinde haritasını temizleyip tekrar deniyor demektir.) 

