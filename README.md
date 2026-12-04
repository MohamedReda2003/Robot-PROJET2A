```mermaid
gantt
    title Planning du projet Robot UGV (basé sur planning_v1.md)
    dateFormat YYYY-MM-DD
    axisFormat %d/%m
    tickInterval 1week
    weekday monday

    section 1 - Vision (CV)
    Audit et choix d'approche (1.1-1.2)        :v1, 2026-09-28, 14d
    Dataset annoté (1.3)                       :v2, after v1, 14d
    Entraînement / calibration (1.4)           :v3, after v2, 14d
    Pixel vers coordonnées + interface bras (1.5-1.6) :crit, v4, after v3, 14d

    section 2 - Bras (MGD/MGI)
    Paramètres DH (2.1)                        :b1, 2026-09-28, 14d
    Modèle géométrique direct (2.2)            :b2, after b1, 14d
    Modèle géométrique inverse (2.3)           :b3, after b2, 14d
    Espace de travail (2.4)                    :b4, after b3, 7d
    Intégration CV, MGI, moteurs (2.5)         :crit, b5, after v4 b4, 14d

    section 3 - Châssis (UGV)
    Cahier des charges + configuration (3.1-3.2) :c1, 2026-09-28, 14d
    CAO du châssis (3.3)                       :c2, after c1, 21d
    Analyse RDM (8)                            :c3, after c1, 7d
    Fabrication et assemblage (3.4)            :c4, after c2, 14d
    Impression 3D des pièces (3.6)             :c5, after c2, 21d
    Validation mécanique (3.5)                 :crit, c6, after c4 c5, 7d

    section 4 - Motorisation
    Choix actionneurs + câblage (4.1-4.2)      :m1, 2026-10-12, 14d
    Firmware bas niveau (4.3)                  :m2, after m1, 14d
    Asservissement PID (4.4)                   :m3, after m2, 14d
    Tests de déplacement (4.5)                 :m4, after m3 c6, 7d

    section 5 - Navigation
    Capteurs de localisation + EKF (5.1-5.2)   :n1, 2026-10-26, 21d
    Détection d'obstacles (5.3)                :n2, 2026-11-09, 21d
    Planification + intégration ROS (5.4-5.5)  :n3, after n1, 21d
    Tests terrain (5.6)                        :n4, after n3 m4, 14d

    section 6 - Interface
    Spécification + choix technique (6.1-6.2)  :i1, 2026-10-19, 7d
    Développement backend (6.3)                :i2, after i1, 28d
    Développement frontend (6.4)               :i3, after i1, 35d
    Tests d'intégration (6.5)                  :i4, after i2 i3, 7d

    section 7 - Intégration et tests
    Intégration matérielle (7.1)               :g1, after c6, 14d
    Intégration logicielle (7.2)               :g2, after b5 i4 n3, 14d
    Tests unitaires par module (7.3)           :g3, after g1, 7d
    Tests système en conditions réelles (7.4)  :crit, g4, after g2 g3 n4, 14d
    Débogage et optimisation (7.5)             :g5, after g4, 7d
    Documentation finale + soutenance (7.6)    :g6, 2026-12-28, 14d
```
