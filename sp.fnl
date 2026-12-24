;; sp1 user configuration and peq presets
;; validate: spcli eval sp.fnl | apply: spcli apply sp.fnl

(local {: pk : ls : hs : peq : compose : auto-preamp : flat} sp1)

(local presets
  {:dyson-neutral
   (peq -4 [(ls 104 -7.16796875 0.70703125)
            (pk 155 0.43359375 2.5)
            (pk 288 1.23046875 2.5)
            (pk 1009 0.9296875 1.52734375)
            (pk 418 -1.19140625 2.5)
            (pk 3162 3.12109375 2.5)
            (pk 2342 1.81640625 2.42578125)
            (pk 4440 1.78125 2.5)
            (hs 1099 -1.5234375 0.70703125)])

   :dyson-harman
   (peq -4 [(ls 124 -1.80078125 0.65234375)
            (pk 1000 0.4765625 1.71875)
            (pk 1822 -1.3671875 1.76953125)
            (pk 3612 1.5703125 1.65625)
            (pk 4482 1.9765625 2.30859375)
            (hs 4967 -1.1953125 0.703125)])

   :dyson-jm1
   (peq -4 [(ls 117 -4.640625 0.70703125)
            (pk 157 0.66015625 2.5)
            (pk 276 0.6640625 2.5)
            (pk 872 0.5703125 1.21484375)
            (pk 428 -0.8125 2.5)
            (pk 2379 1.390625 2.27734375)
            (pk 3149 3.265625 2.46875)
            (pk 4346 1.03125 2.5)
            (hs 1286 -1.3828125 0.70703125)])

   :dyson-preference
   (peq -4 [(ls 73 1.2734375 0.62890625)
            (pk 98 -2.58203125 1.3125)
            (pk 263 0.39453125 1.609375)
            (pk 810 -0.1796875 1.4921875)
            (pk 3215 2.3984375 1.76953125)
            (hs 4600 -1.6171875 0.703125)])})

(local jm1-warm
  (-> presets.dyson-jm1
      (compose [(ls 105 1.5 0.71)])
      (auto-preamp -0.5)))

(local harman-safe
  (auto-preamp presets.dyson-harman -0.5))

{:slot 0
 :output :auto
 :gain :low
 :class-h :auto
 :bypass false
 :spatial :crossfeed
 :loudness {:mode :apple :ref-spl 80 :adaptive false}
 :atmos {:mode :off
         :target :dolby
         :layout :5.1.2
         :dist {:front :mid :side :mid :aux :mid :fc :mid}}
 :bt {:input :auto}
 :routes {:hp  {:slot 0 :bypass true  :ref-spl 80}
          :spk {:slot 3 :bypass true  :ref-spl 80}
          :bt  {:slot 0 :bypass false :ref-spl 80}}
 :hil {:soak-secs 30 :max-underruns 0 :max-overruns 0}
 :slots {:0 jm1-warm
         :1 harman-safe
         :2 presets.dyson-neutral
         :3 flat}}
