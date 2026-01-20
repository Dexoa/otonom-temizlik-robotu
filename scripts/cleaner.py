#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import actionlib
import numpy as np
import math
from nav_msgs.msg import OccupancyGrid
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseWithCovarianceStamped
from actionlib_msgs.msg import GoalStatus

class YerelAkilliTemizlikci:
    def __init__(self):
        rospy.init_node('yerel_akilli_temizlikci')

        rospy.loginfo("Robot konumu bekleniyor (AMCL)...")
        self.konumu_guncelle()
        
        mevcut_x = getattr(self, 'mevcut_x', 0.0)
        mevcut_y = getattr(self, 'mevcut_y', 0.0)
        rospy.loginfo(f"Başlangıç: x={mevcut_x:.2f}, y={mevcut_y:.2f}")

        rospy.loginfo("Harita alınıyor...")
        self.harita_mesaji = rospy.wait_for_message('/map', OccupancyGrid)
        self.harita_matrisi = np.array(self.harita_mesaji.data).reshape(
            (self.harita_mesaji.info.height, self.harita_mesaji.info.width)
        )
        self.cozunurluk = self.harita_mesaji.info.resolution
        self.orijin_x = self.harita_mesaji.info.origin.position.x
        self.orijin_y = self.harita_mesaji.info.origin.position.y
        self.genislik = self.harita_mesaji.info.width
        self.yukseklik = self.harita_mesaji.info.height
        rospy.loginfo("Harita yüklendi.")

        self.istemci = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.istemci.wait_for_server()
        rospy.loginfo("move_base (Navigasyon) hazır.")

    def konumu_guncelle(self):
        try:
            pose = rospy.wait_for_message('/amcl_pose', PoseWithCovarianceStamped, timeout=2.0)
            self.mevcut_x = pose.pose.pose.position.x
            self.mevcut_y = pose.pose.pose.position.y
        except:
            pass

    def arada_duvar_var_mi(self, x1, y1, x2, y2):
        mesafe = math.hypot(x2 - x1, y2 - y1)
        adim_sayisi = int(mesafe / (self.cozunurluk * 1.0)) 

        if adim_sayisi <= 0: return False

        for i in range(adim_sayisi + 1):
            t = i / float(adim_sayisi)
            x = x1 + (x2 - x1) * t
            y = y1 + (y2 - y1) * t
            
            grid_x = int((x - self.orijin_x) / self.cozunurluk)
            grid_y = int((y - self.orijin_y) / self.cozunurluk)

            if 0 <= grid_x < self.genislik and 0 <= grid_y < self.yukseklik:
                if self.harita_matrisi[grid_y][grid_x] == 100:
                    return True
        return False

    def hucre_bos_mu(self, x, y):
        grid_x = int((x - self.orijin_x) / self.cozunurluk)
        grid_y = int((y - self.orijin_y) / self.cozunurluk)

        if grid_x < 0 or grid_x >= self.genislik or grid_y < 0 or grid_y >= self.yukseklik:
            return False

        return self.harita_matrisi[grid_y][grid_x] == 0

    def hedefe_git(self, x, y):
        hedef = MoveBaseGoal()
        hedef.target_pose.header.frame_id = "map"
        hedef.target_pose.header.stamp = rospy.Time.now()
        hedef.target_pose.pose.position.x = x
        hedef.target_pose.pose.position.y = y
        hedef.target_pose.pose.orientation.w = 1.0

        self.istemci.send_goal(hedef)
        basarili = self.istemci.wait_for_result(rospy.Duration(10.0))

        if not basarili:
            self.istemci.cancel_goal()
            return False

        if self.istemci.get_state() == GoalStatus.SUCCEEDED:
            self.konumu_guncelle()
            return True
        return False

    def bolgesel_temizligi_baslat(self):
        ALAN_BOYUTU = 4.0
        ADIM_ARALIGI = 0.5

        min_x = self.mevcut_x - ALAN_BOYUTU / 2
        max_x = self.mevcut_x + ALAN_BOYUTU / 2
        min_y = self.mevcut_y - ALAN_BOYUTU / 2
        max_y = self.mevcut_y + ALAN_BOYUTU / 2

        rospy.loginfo(f"Bölge oluşturuldu: {ALAN_BOYUTU}x{ALAN_BOYUTU}m. Temizlik başlıyor")

        y = min_y
        yon = 1

        while y <= max_y and not rospy.is_shutdown():
            if yon == 1:
                x_listesi = np.arange(min_x, max_x, ADIM_ARALIGI)
            else:
                x_listesi = np.arange(max_x, min_x, -ADIM_ARALIGI)

            for x in x_listesi:
                if not self.hucre_bos_mu(x, y):
                    continue

                if self.arada_duvar_var_mi(self.mevcut_x, self.mevcut_y, x, y):
                    continue

                self.hedefe_git(x, y)

            y += ADIM_ARALIGI
            yon *= -1

        rospy.loginfo("Temizlik tamamlandı.")

if __name__ == '__main__':
    try:
        temizlikci = YerelAkilliTemizlikci()
        temizlikci.bolgesel_temizligi_baslat()
    except rospy.ROSInterruptException:
        pass
