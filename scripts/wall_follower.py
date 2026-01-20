#!/usr/bin/env python3

import rospy
import numpy as np
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class ReaktifNavigasyon:
    def __init__(self):
        rospy.init_node('reaktif_navigasyon')
        
        self.yayinci = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.abone = rospy.Subscriber('/scan', LaserScan, self.lidar_callback)
        
        self.hiz_komutu = Twist()
        
        self.maks_hiz = 0.35
        self.maks_donus_hizi = 1.0
        self.guvenlik_mesafesi = 0.45
        self.pencere_genisligi = 20

    def lidar_callback(self, mesaj):
        mesafeler = np.array(mesaj.ranges)
        
        mesafeler[mesafeler == 0] = 3.0
        mesafeler[np.isinf(mesafeler)] = 3.0
        mesafeler[mesafeler > 3.0] = 0.5

        on_gorunum = np.concatenate((mesafeler[0:30], mesafeler[330:360]))
        min_on_mesafe = np.min(on_gorunum)

        if min_on_mesafe < self.guvenlik_mesafesi:
            self.hiz_komutu.linear.x = -0.15
            self.hiz_komutu.angular.z = 0.5 
            self.yayinci.publish(self.hiz_komutu)
            return

        gecerli_indeksler = np.r_[0:90, 270:360]
        gecerli_mesafeler = mesafeler[gecerli_indeksler]
        
        yumusatilmis_mesafeler = np.convolve(gecerli_mesafeler, np.ones(5)/5, mode='same')

        en_iyi_yerel_indeks = np.argmax(yumusatilmis_mesafeler)
        
        gercek_indeks = gecerli_indeksler[en_iyi_yerel_indeks]
        
        if gercek_indeks < 180:
            hedef_aci = gercek_indeks * (np.pi / 180.0)
        else:
            hedef_aci = (gercek_indeks - 360) * (np.pi / 180.0)

        k_p = 1.5
        self.hiz_komutu.angular.z = np.clip(hedef_aci * k_p, -self.maks_donus_hizi, self.maks_donus_hizi)
        
        hiz_faktoru = max(0.0, 1.0 - (abs(hedef_aci) / (np.pi / 2)))
        self.hiz_komutu.linear.x = self.maks_hiz * hiz_faktoru

        self.yayinci.publish(self.hiz_komutu)

if __name__ == '__main__':
    try:
        ReaktifNavigasyon()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
