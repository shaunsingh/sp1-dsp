;; sp1 user configuration and peq presets
;; validate: spcli eval sp.fnl | apply: spcli apply sp.fnl

(local {: pk : ls : hs : peq} sp1)

;; targets below 6 khz follow one gras rig (crinacle), see verify/fit.py
;; the broad -4.3 db shelf eases what 5128 and gras rigs agree on, a light layer of tape takes the rest
;; their 7..10 khz peaks move from head to head, so nothing narrow is fitted there
;; at most 6 of 10 bands are used, the rest are yours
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

   :dyson-jm1
   (peq -4 [(ls 83 -3.24609375 0.703125)
            (pk 65 -1.80078125 0.55078125)
            (pk 799 0.921875 2.19921875)
            (pk 2534 1.203125 2.19921875)
            (pk 3223 3.01171875 2.19921875)
            (hs 6070 -4.30078125 0.70703125)])

   :dyson-preference
   (peq -4 [(ls 75 1.17578125 0.54296875)
            (pk 303 -0.83984375 1.9140625)
            (pk 815 0.828125 2.19921875)
            (pk 3106 2.62890625 2.19921875)
            (hs 5618 -4.30078125 0.70703125)])})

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
 :loudness {:mode :full :ref-spl 80 :adaptive false}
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
 ;; 2 over-ear -1 db/oct reference
 ;; 3 over-ear crinacle meta preference: -1 db/oct, +5.5 db below 105 hz, softer 3 khz
 :slots {:0 presets.dyson-neutral
         :1 presets.dyson-harman
         :2 presets.dyson-jm1
         :3 presets.dyson-preference}}
