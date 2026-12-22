;; sp-1 programmable config
;; `sp1` global exposes presets, band/shelf/tilt/compose/headroom helpers

(local jm1-warm
  (-> sp1.presets.dyson-jm1
      (sp1.compose [(sp1.shelf :lsq 105 1.5 0.71)])
      (sp1.auto-preamp -0.5)))

(local harman-safe
  (sp1.auto-preamp sp1.presets.dyson-harman -0.5))

{:slot 0
 :output :auto
 :gain :low
 :class-h :auto
 :bypass false
 :spatial :crossfeed
 :loudness {:mode :apple :ref-spl 80}
 :atmos {:mode :off :layout :5.1.2}
 :hil {:soak-secs 30 :max-underruns 0 :max-overruns 0}
 :slots {:0 jm1-warm
         :1 harman-safe
         :2 sp1.presets.dyson-neutral
         :3 sp1.presets.flat}}
