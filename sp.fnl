;; sp1 user configuration and peq presets
;; validate: spcli eval sp.fnl | apply: spcli apply sp.fnl

(local {: pk : ls : hs : peq} sp1)

;; slots 0-1 follow gras curves below 6 khz with a broad -4.3 db shelf (see verify/fit.py)
;; slot 2 is a 10-band 20 hz..16 khz physical crinear daybreak match using dual-rig (gras + 5128) enhanced+anc consensus
;; slot 3 is an over-ear meta preference with ls 40 +1.25, flat 200-500 hz, 3/4.7 khz fill, 7.0 khz daybreak peak match via 7450 -4.3125, and -3.00 db 8.5 khz shelf
(local presets
  {:dyson-neutral
   (peq -4 [(ls 99 -7.33984375 0.703125)
            (pk 443 -0.46484375 2.19140625)
            (pk 2461 1.4609375 2.19921875)
            (pk 3255 2.7109375 2.19921875)
            (pk 3985 0.56640625 2.19921875)
            (hs 6400 -4.30078125 0.70703125)])

   :dyson-harman
   (peq -4 [(ls 123 -1.96484375 0.703125)
            (pk 242 -0.69140625 1.58984375)
            (pk 1806 -1.06640625 2.19921875)
            (pk 3395 2.21484375 2.19921875)
            (pk 4622 1.3125 2.19921875)
            (hs 7350 -4.30078125 0.70703125)])

   :dyson-daybreak
   (peq -6 [(pk 20 5.32421875 0.87109375)
            (pk 173 0.92578125 0.7265625)
            (pk 404 0.796875 0.81640625)
            (pk 1067 1.6953125 1.1875)
            (pk 3017 4.64453125 1.875)
            (pk 4650 4.33984375 2.59375)
            (pk 8129 -4.71875 2.3203125)
            (pk 10259 0.76171875 3.4609375)
            (pk 15757 5.8046875 1.50390625)
            (hs 7720 -3.66796875 0.70703125)])

   :dyson-preference
   (peq -4 [(ls 40 1.25 0.70703125)
            (pk 3000 2.25 1.19921875)
            (pk 4700 0.875 1.75)
            (pk 7450 -4.3125 1.875)
            (hs 8500 -3.0 0.70703125)])})

;; personal sine sweep example, steps in guide.md
;; use your own peak frequencies, then put tuned in :slots, e.g. :0 tuned
;; (local tuned
;;   (sp1.compose presets.dyson-neutral
;;     [(pk 7400 -2.5 3)
;;      (pk 9100 -2 4)]))

{:slot 0
 :gain :high
 :class-h :auto
 :bypass false
 :spatial :dolby
 :loudness {:mode :apple :ref-spl 80 :adaptive false}
 :atmos {:mode :mid}
 ;; the slot fn+t1 returns to, only slot 4 takes these distances, the first fader moves the others
 :surround {:slot 2
            :custom {:front :near :fc :near :side :mid :aux :mid}}
 :visualizer true
 :bt {:input :auto}
 :dyson {:eq-lock false}
 :routes {:hp  {:slot 0 :bypass true  :ref-spl 80}
          :spk {:slot 3 :bypass true  :ref-spl 80}
          :bt  {:slot 0 :bypass false :ref-spl 98}}
 :hil {:soak-secs 30 :max-underruns 0 :max-overruns 0}
 ;; 0 ief neutral 2023 | 1 harman oe 2018
 ;; 2 physical crinear daybreak 1:1 match (20 hz..16 khz, 10 bands, dual-rig consensus)
 ;; 3 over-ear meta preference: ls 40 +1.25, flat 200-500 hz, 3/4.7 khz fill, 7.0 khz daybreak peak match (7450 -4.3125), -3.00 db 8.5 khz shelf
 :slots {:0 presets.dyson-neutral
         :1 presets.dyson-harman
         :2 presets.dyson-daybreak
         :3 presets.dyson-preference}}
