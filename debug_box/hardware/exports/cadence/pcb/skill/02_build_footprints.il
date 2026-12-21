; Allegro PCB Editor SKILL Footprint Builder (29 verified LCSC footprints, pure ASCII)
; Verified APIs: axlNewDesign, axlDBChangeDesignUnits, axlDBChangeDesignExtents,
;                make_axlTextOrientation, make_axlPinText, axlDBCreatePin,
;                axlDBCreateLine, axlPathStart, axlPathLine, axlDBCreateShape,
;                axlDBCreateText, axlSaveDesign, axlCompileSymbol

procedure(dbxPlacePin(padName loc pNum rotDeg)
  let((txtO pinTxt)
    if(and(pNum strlen(pNum) > 0) then
      txtO = make_axlTextOrientation(?textBlock "1" ?justify "center" ?rotation 0.0)
      pinTxt = make_axlPinText(?number pNum ?offset 0.0:0.0 ?text txtO)
      axlDBCreatePin(padName loc pinTxt rotDeg)
    else
      axlDBCreatePin(padName loc nil rotDeg)
    )
  )
)

procedure(dbxBuildOneFootprint(symDir symName padsList silkLines bndBox)
  let((draPath x1 y1 x2 y2 pbPath refOri)
    draPath = sprintf(nil "%s/%s.dra" symDir symName)
    axlNewDesign(?design draPath ?type "package")
    axlDBChangeDesignUnits("millimeters" 4)
    axlDBChangeDesignExtents(list(-50.0:-50.0 50.0:50.0))
    foreach(p padsList
      ; p = list(padName px py pinNum localRot)
      dbxPlacePin(nth(0 p) list(nth(1 p) nth(2 p)) nth(3 p) nth(4 p))
    )
    foreach(seg silkLines
      axlDBCreateLine(list(list(nth(0 seg) nth(1 seg)) list(nth(2 seg) nth(3 seg))) 0.12 "PACKAGE GEOMETRY/SILKSCREEN_TOP")
      axlDBCreateLine(list(list(nth(0 seg) nth(1 seg)) list(nth(2 seg) nth(3 seg))) 0.05 "PACKAGE GEOMETRY/ASSEMBLY_TOP")
    )
    x1 = nth(0 bndBox) y1 = nth(1 bndBox) x2 = nth(2 bndBox) y2 = nth(3 bndBox)
    pbPath = axlPathStart(list(x1:y1))
    axlPathLine(pbPath 0.0 x2:y1)
    axlPathLine(pbPath 0.0 x2:y2)
    axlPathLine(pbPath 0.0 x1:y2)
    axlPathLine(pbPath 0.0 x1:y1)
    axlDBCreateShape(pbPath t "PACKAGE GEOMETRY/PLACE_BOUND_TOP")
    refOri = make_axlTextOrientation(?textBlock "1" ?justify "center" ?rotation 0.0)
    axlDBCreateText("REF" list((x1 + x2) * 0.5 y2 + 0.5) refOri "REF DES/SILKSCREEN_TOP")
    axlDBCreateText("REF" list((x1 + x2) * 0.5 (y1 + y2) * 0.5) refOri "REF DES/ASSEMBLY_TOP")
    axlSaveDesign(?design draPath ?noConfirm t)
    errset(axlCompileSymbol())
    printf("  [PKG] %s (%d pads, %d silk)\n" symName length(padsList) length(silkLines))
  )
)

procedure(dbxBuildFootprints(symDir)
  printf("=== [02] Building %d verified LCSC footprints (.dra/.psm) ===\n" 29)
  axlSetVariable("padpath" sprintf(nil "%s ." symDir))
  ; CAP_0603 | KiCad: C_0603_1608Metric | LCSC: C19666
  dbxBuildOneFootprint(symDir "CAP_0603"
    list(
      list("SM_RR_900X950_R225" -0.7750 0.0000 "1" 0.0)
      list("SM_RR_900X950_R225" 0.7750 0.0000 "2" 0.0)
    )
    list(
      list(-0.1406 0.5100 0.1406 0.5100)
      list(-0.1406 -0.5100 0.1406 -0.5100)
    )
    list(-1.3250 -0.6100 1.3250 0.6100)
  )
  ; CAP_0805 | KiCad: C_0805_2012Metric | LCSC: C45783
  dbxBuildOneFootprint(symDir "CAP_0805"
    list(
      list("SM_RR_1000X1450_R250" -0.9500 0.0000 "1" 0.0)
      list("SM_RR_1000X1450_R250" 0.9500 -0.0000 "2" 0.0)
    )
    list(
      list(-0.2613 -0.7350 0.2613 -0.7350)
      list(-0.2613 0.7350 0.2613 0.7350)
    )
    list(-1.5500 -0.8350 1.5500 0.8350)
  )
  ; CAP_1206 | KiCad: C_1206_3216Metric | LCSC: C12891
  dbxBuildOneFootprint(symDir "CAP_1206"
    list(
      list("SM_RR_1150X1800_R250" -1.4750 0.0000 "1" 0.0)
      list("SM_RR_1150X1800_R250" 1.4750 -0.0000 "2" 0.0)
    )
    list(
      list(-0.7113 -0.9100 0.7113 -0.9100)
      list(-0.7113 0.9100 0.7113 0.9100)
    )
    list(-2.1500 -1.0100 2.1500 1.0100)
  )
  ; DCJACK_55X21_DC005 | KiCad: BarrelJack_CUI_PJ-102AH_Horizontal | LCSC: C381116
  dbxBuildOneFootprint(symDir "DCJACK_55X21_DC005"
    list(
      list("TH_R_2600X2600_D1600" -0.0000 0.0000 "1" 0.0)
      list("TH_C_2600X2600_D1600" 0.0000 -6.0000 "2" 0.0)
      list("TH_C_2600X2600_D1600" 4.7000 -3.0000 "3" 0.0)
    )
    list(
      list(-4.8400 1.0400 -3.1000 1.0400)
      list(-4.8400 -0.7000 -4.8400 1.0400)
      list(-4.6000 0.8000 -1.8000 0.8000)
      list(-4.6000 -13.8000 -4.6000 0.8000)
      list(1.8000 0.8000 4.6000 0.8000)
      list(4.6000 0.8000 4.6000 -1.2000)
      list(4.6000 -4.8000 4.6000 -13.8000)
      list(4.6000 -13.8000 -4.6000 -13.8000)
    )
    list(-4.9400 -13.9000 6.1000 1.4000)
  )
  ; DIP4_SMD_P127 | KiCad: SW_DIP_SPSTx04_Slide_KingTek_DSHP04TS_W7.62mm_P1.27mm | LCSC: C6386919
  dbxBuildOneFootprint(symDir "DIP4_SMD_P127"
    list(
      list("SM_R_1270X760" -3.8100 1.9050 "1" 0.0)
      list("SM_R_1270X760" -3.8100 0.6350 "2" 0.0)
      list("SM_R_1270X760" -3.8100 -0.6350 "3" 0.0)
      list("SM_R_1270X760" -3.8100 -1.9050 "4" 0.0)
      list("SM_R_1270X760" 3.8100 -1.9050 "5" 0.0)
      list("SM_R_1270X760" 3.8100 -0.6350 "6" 0.0)
      list("SM_R_1270X760" 3.8100 0.6350 "7" 0.0)
      list("SM_R_1270X760" 3.8100 1.9050 "8" 0.0)
    )
    list(
      list(-4.4460 2.5850 -2.7600 2.5850)
      list(-2.7600 3.4010 -2.7600 2.5850)
      list(-2.7600 3.4010 2.7600 3.4010)
      list(-2.7600 -1.9660 -2.7600 -3.4010)
      list(-2.7600 -3.4010 2.7600 -3.4010)
      list(2.7600 3.4010 2.7600 1.9660)
      list(2.7600 -1.9660 2.7600 -3.4010)
    )
    list(-4.5460 -3.5010 4.5450 3.5010)
  )
  ; DO214AC_SMA | KiCad: D_SMA | LCSC: C8678
  dbxBuildOneFootprint(symDir "DO214AC_SMA"
    list(
      list("SM_RR_2500X1800_R250" -2.0000 0.0000 "1" 0.0)
      list("SM_RR_2500X1800_R250" 2.0000 -0.0000 "2" 0.0)
    )
    list(
      list(-3.5100 -1.6500 2.0000 -1.6500)
      list(-3.5100 1.6500 -3.5100 -1.6500)
      list(-3.5100 1.6500 2.0000 1.6500)
    )
    list(-3.6100 -1.7500 3.3500 1.7500)
  )
  ; FB_0805 | KiCad: L_0805_2012Metric | LCSC: C1017
  dbxBuildOneFootprint(symDir "FB_0805"
    list(
      list("SM_RR_875X1200_R219" -1.0625 0.0000 "1" 0.0)
      list("SM_RR_875X1200_R219" 1.0625 0.0000 "2" 0.0)
    )
    list(
      list(-0.3996 0.5600 0.3996 0.5600)
      list(-0.3996 -0.5600 0.3996 -0.5600)
    )
    list(-1.6000 -0.7000 1.6000 0.7000)
  )
  ; FUSE_1206 | KiCad: Fuse_1206_3216Metric | LCSC: C49318391
  dbxBuildOneFootprint(symDir "FUSE_1206"
    list(
      list("SM_RR_1250X1750_R250" -1.4000 0.0000 "1" 0.0)
      list("SM_RR_1250X1750_R250" 1.4000 0.0000 "2" 0.0)
    )
    list(
      list(-0.6021 0.9100 0.6021 0.9100)
      list(-0.6021 -0.9100 0.6021 -0.9100)
    )
    list(-2.1250 -1.0100 2.1250 1.0100)
  )
  ; HDR_1X2_P254_V | KiCad: PinHeader_1x02_P2.54mm_Vertical | LCSC: C42431798
  dbxBuildOneFootprint(symDir "HDR_1X2_P254_V"
    list(
      list("TH_R_1700X1700_D1000" 0.0000 0.0000 "1" 0.0)
      list("TH_O_1700X1700_D1000" 0.0000 -2.5400 "2" 0.0)
    )
    list(
      list(-1.3300 1.3300 -0.0000 1.3300)
      list(-1.3300 -0.0000 -1.3300 1.3300)
      list(-1.3300 -1.2700 -1.3300 -3.8700)
      list(-1.3300 -1.2700 1.3300 -1.2700)
      list(-1.3300 -3.8700 1.3300 -3.8700)
      list(1.3300 -1.2700 1.3300 -3.8700)
    )
    list(-1.4300 -3.9700 1.4300 1.4300)
  )
  ; HDR_1X4_P254_V | KiCad: PinHeader_1x04_P2.54mm_Vertical | LCSC: C5116483
  dbxBuildOneFootprint(symDir "HDR_1X4_P254_V"
    list(
      list("TH_R_1700X1700_D1000" 0.0000 0.0000 "1" 0.0)
      list("TH_O_1700X1700_D1000" 0.0000 -2.5400 "2" 0.0)
      list("TH_O_1700X1700_D1000" 0.0000 -5.0800 "3" 0.0)
      list("TH_O_1700X1700_D1000" 0.0000 -7.6200 "4" 0.0)
    )
    list(
      list(-1.3300 1.3300 -0.0000 1.3300)
      list(-1.3300 -0.0000 -1.3300 1.3300)
      list(-1.3300 -1.2700 -1.3300 -8.9500)
      list(-1.3300 -1.2700 1.3300 -1.2700)
      list(-1.3300 -8.9500 1.3300 -8.9500)
      list(1.3300 -1.2700 1.3300 -8.9500)
    )
    list(-1.4300 -9.0500 1.4300 1.4300)
  )
  ; IDC_2X10_P254_V | KiCad: IDC-Header_2x10_P2.54mm_Vertical | LCSC: C2764589
  dbxBuildOneFootprint(symDir "IDC_2X10_P254_V"
    list(
      list("TH_RR_1700X1700_D1000" 0.0000 0.0000 "1" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 0.0000 "2" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -2.5400 "3" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -2.5400 "4" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -5.0800 "5" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -5.0800 "6" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -7.6200 "7" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -7.6200 "8" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -10.1600 "9" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -10.1600 "10" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -12.7000 "11" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -12.7000 "12" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -15.2400 "13" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -15.2400 "14" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -17.7800 "15" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -17.7800 "16" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -20.3200 "17" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -20.3200 "18" 0.0)
      list("TH_C_1700X1700_D1000" 0.0000 -22.8600 "19" 0.0)
      list("TH_C_1700X1700_D1000" 2.5400 -22.8600 "20" 0.0)
    )
    list(
      list(-4.6800 0.5000 -4.6800 -0.5000)
      list(-4.6800 -0.5000 -3.6800 -0.0000)
      list(-3.6800 -0.0000 -4.6800 0.5000)
      list(-3.2900 5.2100 5.8300 5.2100)
      list(-3.2900 -9.3800 -1.9800 -9.3800)
      list(-3.2900 -28.0700 -3.2900 5.2100)
      list(-1.9800 3.9100 4.5200 3.9100)
      list(-1.9800 -9.3800 -1.9800 3.9100)
      list(-1.9800 -13.4800 -3.2900 -13.4800)
      list(-1.9800 -13.4800 -1.9800 -13.4800)
      list(-1.9800 -26.7700 -1.9800 -13.4800)
      list(4.5200 3.9100 4.5200 -26.7700)
      list(4.5200 -26.7700 -1.9800 -26.7700)
      list(5.8300 5.2100 5.8300 -28.0700)
      list(5.8300 -28.0700 -3.2900 -28.0700)
    )
    list(-4.7800 -28.1700 5.9300 5.3100)
  )
  ; IND_1210 | KiCad: L_1210_3225Metric | LCSC: C49332932
  dbxBuildOneFootprint(symDir "IND_1210"
    list(
      list("SM_RR_1250X2650_R250" -1.4000 0.0000 "1" 0.0)
      list("SM_RR_1250X2650_R250" 1.4000 -0.0000 "2" 0.0)
    )
    list(
      list(-0.6021 -1.3600 0.6021 -1.3600)
      list(-0.6021 1.3600 0.6021 1.3600)
    )
    list(-2.1250 -1.4600 2.1250 1.4600)
  )
  ; IND_6045_SMD | KiCad: L_Bourns_SRN6045TA | LCSC: C78804
  dbxBuildOneFootprint(symDir "IND_6045_SMD"
    list(
      list("SM_R_2350X5100" -2.0750 0.0000 "1" 0.0)
      list("SM_R_2350X5100" 2.0750 -0.0000 "2" 0.0)
    )
    list(
      list(-3.1000 -3.1000 -3.1000 -2.6500)
      list(-3.1000 3.1000 -3.1000 2.6500)
      list(-3.1000 3.1000 3.1000 3.1000)
      list(3.1000 -3.1000 -3.1000 -3.1000)
      list(3.1000 -3.1000 3.1000 -2.6500)
      list(3.1000 3.1000 3.1000 2.6500)
    )
    list(-3.3500 -3.2000 3.3500 3.2000)
  )
  ; JST_PH20_4P_V | KiCad: JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical | LCSC: C131334
  dbxBuildOneFootprint(symDir "JST_PH20_4P_V"
    list(
      list("TH_RR_1200X1750_D750" 0.0000 0.0000 "1" 0.0)
      list("TH_O_1200X1750_D750" 2.0000 0.0000 "2" 0.0)
      list("TH_O_1200X1750_D750" 4.0000 0.0000 "3" 0.0)
      list("TH_O_1200X1750_D750" 6.0000 0.0000 "4" 0.0)
    )
    list(
      list(-2.3600 2.1100 -2.3600 0.8600)
      list(-2.0600 1.8100 -2.0600 -2.9100)
      list(-2.0600 0.5000 -1.4500 0.5000)
      list(-2.0600 -0.8000 -1.4500 -0.8000)
      list(-2.0600 -2.9100 8.0600 -2.9100)
      list(-1.4500 1.2000 -1.4500 -2.3000)
      list(-1.4500 -2.3000 7.4500 -2.3000)
      list(-1.1100 2.1100 -2.3600 2.1100)
      list(-0.6000 2.0100 -0.6000 1.8100)
      list(-0.3000 2.0100 -0.6000 2.0100)
      list(-0.3000 1.9100 -0.6000 1.9100)
      list(-0.3000 1.8100 -0.3000 2.0100)
      list(0.5000 1.8100 0.5000 1.2000)
      list(0.5000 1.2000 -1.4500 1.2000)
      list(0.9000 -1.8000 1.1000 -1.8000)
      list(0.9000 -2.3000 0.9000 -1.8000)
      list(1.0000 -2.3000 1.0000 -1.8000)
      list(1.1000 -1.8000 1.1000 -2.3000)
      list(2.9000 -1.8000 3.1000 -1.8000)
      list(2.9000 -2.3000 2.9000 -1.8000)
      list(3.0000 -2.3000 3.0000 -1.8000)
      list(3.1000 -1.8000 3.1000 -2.3000)
      list(4.9000 -1.8000 5.1000 -1.8000)
      list(4.9000 -2.3000 4.9000 -1.8000)
      list(5.0000 -2.3000 5.0000 -1.8000)
      list(5.1000 -1.8000 5.1000 -2.3000)
      list(5.5000 1.2000 5.5000 1.8100)
      list(7.4500 1.2000 5.5000 1.2000)
      list(7.4500 -2.3000 7.4500 1.2000)
      list(8.0600 1.8100 -2.0600 1.8100)
      list(8.0600 0.5000 7.4500 0.5000)
      list(8.0600 -0.8000 7.4500 -0.8000)
      list(8.0600 -2.9100 8.0600 1.8100)
    )
    list(-2.4600 -3.0100 8.1600 2.2100)
  )
  ; LED_0603 | KiCad: LED_0603_1608Metric | LCSC: C72043
  dbxBuildOneFootprint(symDir "LED_0603"
    list(
      list("SM_RR_875X950_R219" -0.7875 0.0000 "1" 0.0)
      list("SM_RR_875X950_R219" 0.7875 0.0000 "2" 0.0)
    )
    list(
      list(-1.4850 0.7350 -1.4850 -0.7350)
      list(-1.4850 -0.7350 0.8000 -0.7350)
      list(0.8000 0.7350 -1.4850 0.7350)
    )
    list(-1.5850 -0.8350 1.3250 0.8350)
  )
  ; LED_0805 | KiCad: LED_0805_2012Metric | LCSC: C72038
  dbxBuildOneFootprint(symDir "LED_0805"
    list(
      list("SM_RR_975X1400_R244" -0.9375 0.0000 "1" 0.0)
      list("SM_RR_975X1400_R244" 0.9375 0.0000 "2" 0.0)
    )
    list(
      list(-1.6850 0.9600 -1.6850 -0.9600)
      list(-1.6850 -0.9600 1.0000 -0.9600)
      list(1.0000 0.9600 -1.6850 0.9600)
    )
    list(-1.7850 -1.0600 1.5250 1.0600)
  )
  ; LQFP48_7X7_P050 | KiCad: LQFP-48_7x7mm_P0.5mm | LCSC: C529355
  dbxBuildOneFootprint(symDir "LQFP48_7X7_P050"
    list(
      list("SM_RR_1475X300_R75" -4.1625 2.7500 "1" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 2.2500 "2" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 1.7500 "3" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 1.2500 "4" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 0.7500 "5" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 0.2500 "6" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 -0.2500 "7" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 -0.7500 "8" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 -1.2500 "9" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 -1.7500 "10" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 -2.2500 "11" 0.0)
      list("SM_RR_1475X300_R75" -4.1625 -2.7500 "12" 0.0)
      list("SM_RR_300X1475_R75" -2.7500 -4.1625 "13" 0.0)
      list("SM_RR_300X1475_R75" -2.2500 -4.1625 "14" 0.0)
      list("SM_RR_300X1475_R75" -1.7500 -4.1625 "15" 0.0)
      list("SM_RR_300X1475_R75" -1.2500 -4.1625 "16" 0.0)
      list("SM_RR_300X1475_R75" -0.7500 -4.1625 "17" 0.0)
      list("SM_RR_300X1475_R75" -0.2500 -4.1625 "18" 0.0)
      list("SM_RR_300X1475_R75" 0.2500 -4.1625 "19" 0.0)
      list("SM_RR_300X1475_R75" 0.7500 -4.1625 "20" 0.0)
      list("SM_RR_300X1475_R75" 1.2500 -4.1625 "21" 0.0)
      list("SM_RR_300X1475_R75" 1.7500 -4.1625 "22" 0.0)
      list("SM_RR_300X1475_R75" 2.2500 -4.1625 "23" 0.0)
      list("SM_RR_300X1475_R75" 2.7500 -4.1625 "24" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 -2.7500 "25" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 -2.2500 "26" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 -1.7500 "27" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 -1.2500 "28" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 -0.7500 "29" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 -0.2500 "30" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 0.2500 "31" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 0.7500 "32" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 1.2500 "33" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 1.7500 "34" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 2.2500 "35" 0.0)
      list("SM_RR_1475X300_R75" 4.1625 2.7500 "36" 0.0)
      list("SM_RR_300X1475_R75" 2.7500 4.1625 "37" 0.0)
      list("SM_RR_300X1475_R75" 2.2500 4.1625 "38" 0.0)
      list("SM_RR_300X1475_R75" 1.7500 4.1625 "39" 0.0)
      list("SM_RR_300X1475_R75" 1.2500 4.1625 "40" 0.0)
      list("SM_RR_300X1475_R75" 0.7500 4.1625 "41" 0.0)
      list("SM_RR_300X1475_R75" 0.2500 4.1625 "42" 0.0)
      list("SM_RR_300X1475_R75" -0.2500 4.1625 "43" 0.0)
      list("SM_RR_300X1475_R75" -0.7500 4.1625 "44" 0.0)
      list("SM_RR_300X1475_R75" -1.2500 4.1625 "45" 0.0)
      list("SM_RR_300X1475_R75" -1.7500 4.1625 "46" 0.0)
      list("SM_RR_300X1475_R75" -2.2500 4.1625 "47" 0.0)
      list("SM_RR_300X1475_R75" -2.7500 4.1625 "48" 0.0)
    )
    list(
      list(-3.6100 3.6100 -3.6100 3.1600)
      list(-3.6100 -3.6100 -3.6100 -3.1600)
      list(-3.1600 3.6100 -3.6100 3.6100)
      list(-3.1600 -3.6100 -3.6100 -3.6100)
      list(3.1600 3.6100 3.6100 3.6100)
      list(3.1600 -3.6100 3.6100 -3.6100)
      list(3.6100 3.6100 3.6100 3.1600)
      list(3.6100 -3.6100 3.6100 -3.1600)
    )
    list(-5.0000 -5.0000 5.0000 5.0000)
  )
  ; MH_M2P5_2P7MM | KiCad: MountingHole_2.7mm_M2.5_Pad_Via | LCSC: MECH
  dbxBuildOneFootprint(symDir "MH_M2P5_2P7MM"
    list(
      list("TH_C_800X800_D500" -2.0250 0.0000 "1" 0.0)
      list("TH_C_800X800_D500" -1.4319 1.4319 "1" 0.0)
      list("TH_C_800X800_D500" -1.4319 -1.4319 "1" 0.0)
      list("TH_C_800X800_D500" 0.0000 2.0250 "1" 0.0)
      list("TH_C_5400X5400_D2700" 0.0000 0.0000 "1" 0.0)
      list("TH_C_800X800_D500" 0.0000 -2.0250 "1" 0.0)
      list("TH_C_800X800_D500" 1.4319 1.4319 "1" 0.0)
      list("TH_C_800X800_D500" 1.4319 -1.4319 "1" 0.0)
      list("TH_C_800X800_D500" 2.0250 0.0000 "1" 0.0)
    )
    list(
    )
    list(-2.8000 -2.8000 2.8000 2.8000)
  )
  ; MSOP8_3X3_P065 | KiCad: MSOP-8_3x3mm_P0.65mm | LCSC: C1849430
  dbxBuildOneFootprint(symDir "MSOP8_3X3_P065"
    list(
      list("SM_RR_1625X400_R100" -2.1125 0.9750 "1" 0.0)
      list("SM_RR_1625X400_R100" -2.1125 0.3250 "2" 0.0)
      list("SM_RR_1625X400_R100" -2.1125 -0.3250 "3" 0.0)
      list("SM_RR_1625X400_R100" -2.1125 -0.9750 "4" 0.0)
      list("SM_RR_1625X400_R100" 2.1125 -0.9750 "5" 0.0)
      list("SM_RR_1625X400_R100" 2.1125 -0.3250 "6" 0.0)
      list("SM_RR_1625X400_R100" 2.1125 0.3250 "7" 0.0)
      list("SM_RR_1625X400_R100" 2.1125 0.9750 "8" 0.0)
    )
    list(
      list(-0.0000 -1.6100 -1.5000 -1.6100)
      list(-0.0000 -1.6100 1.5000 -1.6100)
      list(0.0000 1.6100 -1.5000 1.6100)
      list(0.0000 1.6100 1.5000 1.6100)
    )
    list(-3.0250 -1.7100 3.0250 1.7100)
  )
  ; RES_0603 | KiCad: R_0603_1608Metric | LCSC: C25804
  dbxBuildOneFootprint(symDir "RES_0603"
    list(
      list("SM_RR_800X950_R200" -0.8250 0.0000 "1" 0.0)
      list("SM_RR_800X950_R200" 0.8250 0.0000 "2" 0.0)
    )
    list(
      list(-0.2373 0.5225 0.2373 0.5225)
      list(-0.2373 -0.5225 0.2373 -0.5225)
    )
    list(-1.3250 -0.6225 1.3250 0.6225)
  )
  ; RES_1206 | KiCad: R_1206_3216Metric | LCSC: C17901
  dbxBuildOneFootprint(symDir "RES_1206"
    list(
      list("SM_RR_1125X1750_R250" -1.4625 0.0000 "1" 0.0)
      list("SM_RR_1125X1750_R250" 1.4625 0.0000 "2" 0.0)
    )
    list(
      list(-0.7271 0.9100 0.7271 0.9100)
      list(-0.7271 -0.9100 0.7271 -0.9100)
    )
    list(-2.1250 -1.0100 2.1250 1.0100)
  )
  ; SOIC16_39X99_P127 | KiCad: SOIC-16_3.9x9.9mm_P1.27mm | LCSC: C5947
  dbxBuildOneFootprint(symDir "SOIC16_39X99_P127"
    list(
      list("SM_RR_1950X600_R150" -2.4750 4.4450 "1" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 3.1750 "2" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 1.9050 "3" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 0.6350 "4" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 -0.6350 "5" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 -1.9050 "6" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 -3.1750 "7" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 -4.4450 "8" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 -4.4450 "9" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 -3.1750 "10" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 -1.9050 "11" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 -0.6350 "12" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 0.6350 "13" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 1.9050 "14" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 3.1750 "15" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 4.4450 "16" 0.0)
    )
    list(
      list(-0.0000 -5.0600 -1.9500 -5.0600)
      list(-0.0000 -5.0600 1.9500 -5.0600)
      list(0.0000 5.0600 -1.9500 5.0600)
      list(0.0000 5.0600 1.9500 5.0600)
    )
    list(-3.5500 -5.1600 3.5500 5.1600)
  )
  ; SOIC8_39X49_P127 | KiCad: SOIC-8_3.9x4.9mm_P1.27mm | LCSC: C2058498
  dbxBuildOneFootprint(symDir "SOIC8_39X49_P127"
    list(
      list("SM_RR_1950X600_R150" -2.4750 1.9050 "1" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 0.6350 "2" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 -0.6350 "3" 0.0)
      list("SM_RR_1950X600_R150" -2.4750 -1.9050 "4" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 -1.9050 "5" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 -0.6350 "6" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 0.6350 "7" 0.0)
      list("SM_RR_1950X600_R150" 2.4750 1.9050 "8" 0.0)
    )
    list(
      list(-0.0000 -2.5600 -1.9500 -2.5600)
      list(-0.0000 -2.5600 1.9500 -2.5600)
      list(0.0000 2.5600 -1.9500 2.5600)
      list(0.0000 2.5600 1.9500 2.5600)
    )
    list(-3.5500 -2.6600 3.5500 2.6600)
  )
  ; SOT23_5 | KiCad: SOT-23-5 | LCSC: C55136
  dbxBuildOneFootprint(symDir "SOT23_5"
    list(
      list("SM_RR_1325X600_R150" -1.1375 0.9500 "1" 0.0)
      list("SM_RR_1325X600_R150" -1.1375 0.0000 "2" 0.0)
      list("SM_RR_1325X600_R150" -1.1375 -0.9500 "3" 0.0)
      list("SM_RR_1325X600_R150" 1.1375 -0.9500 "4" 0.0)
      list("SM_RR_1325X600_R150" 1.1375 0.9500 "5" 0.0)
    )
    list(
      list(0.0000 1.5600 -0.8000 1.5600)
      list(0.0000 1.5600 0.8000 1.5600)
      list(0.0000 -1.5600 -0.8000 -1.5600)
      list(0.0000 -1.5600 0.8000 -1.5600)
    )
    list(-1.9000 -1.6600 1.9000 1.6600)
  )
  ; SOT23_6 | KiCad: SOT-23-6 | LCSC: C7519
  dbxBuildOneFootprint(symDir "SOT23_6"
    list(
      list("SM_RR_1325X600_R150" -1.1375 0.9500 "1" 0.0)
      list("SM_RR_1325X600_R150" -1.1375 0.0000 "2" 0.0)
      list("SM_RR_1325X600_R150" -1.1375 -0.9500 "3" 0.0)
      list("SM_RR_1325X600_R150" 1.1375 -0.9500 "4" 0.0)
      list("SM_RR_1325X600_R150" 1.1375 0.0000 "5" 0.0)
      list("SM_RR_1325X600_R150" 1.1375 0.9500 "6" 0.0)
    )
    list(
      list(0.0000 1.5600 -0.8000 1.5600)
      list(0.0000 1.5600 0.8000 1.5600)
      list(0.0000 -1.5600 -0.8000 -1.5600)
      list(0.0000 -1.5600 0.8000 -1.5600)
    )
    list(-1.9000 -1.6600 1.9000 1.6600)
  )
  ; SW_TACT_51X51_SMD | KiCad: SW_Tactile_SPST_NO_Straight_CK_PTS636Sx25SMTRLFS | LCSC: C318884
  dbxBuildOneFootprint(symDir "SW_TACT_51X51_SMD"
    list(
      list("SM_R_1250X1000" -3.8750 0.0000 "1" 0.0)
      list("SM_R_1250X1000" 3.8750 0.0000 "2" 0.0)
    )
    list(
      list(-3.2000 2.0000 -3.2000 0.8000)
      list(-3.2000 -0.8000 -3.2000 -2.0000)
      list(-3.2000 -2.0000 3.2000 -2.0000)
      list(3.2000 2.0000 -3.2000 2.0000)
      list(3.2000 0.8000 3.2000 2.0000)
      list(3.2000 -2.0000 3.2000 -0.8000)
    )
    list(-4.6000 -2.1000 4.6000 2.1000)
  )
  ; TSOT23_8 | KiCad: TSOT-23-8 | LCSC: C45889
  dbxBuildOneFootprint(symDir "TSOT23_8"
    list(
      list("SM_RR_1325X500_R125" -1.1375 0.9750 "1" 0.0)
      list("SM_RR_1325X500_R125" -1.1375 0.3250 "2" 0.0)
      list("SM_RR_1325X500_R125" -1.1375 -0.3250 "3" 0.0)
      list("SM_RR_1325X500_R125" -1.1375 -0.9750 "4" 0.0)
      list("SM_RR_1325X500_R125" 1.1375 -0.9750 "5" 0.0)
      list("SM_RR_1325X500_R125" 1.1375 -0.3250 "6" 0.0)
      list("SM_RR_1325X500_R125" 1.1375 0.3250 "7" 0.0)
      list("SM_RR_1325X500_R125" 1.1375 0.9750 "8" 0.0)
    )
    list(
      list(-0.0000 -1.5600 -0.8000 -1.5600)
      list(-0.0000 -1.5600 0.8000 -1.5600)
      list(0.0000 1.5600 -0.8000 1.5600)
      list(0.0000 1.5600 0.8000 1.5600)
    )
    list(-1.9000 -1.6600 1.9000 1.6600)
  )
  ; USBC_16P_TYPEC31M12 | KiCad: USB_C_Receptacle_HRO_TYPE-C-31-M-12 | LCSC: C165948
  dbxBuildOneFootprint(symDir "USBC_16P_TYPEC31M12"
    list(
      list("NP_C_650X650_D650" -2.8900 2.6000 "" 0.0)
      list("NP_C_650X650_D650" 2.8900 2.6000 "" 0.0)
      list("SM_R_600X1450" -3.2500 4.0450 "A1" 0.0)
      list("SM_R_600X1450" -2.4500 4.0450 "A4" 0.0)
      list("SM_R_300X1450" -1.2500 4.0450 "A5" 0.0)
      list("SM_R_300X1450" -0.2500 4.0450 "A6" 0.0)
      list("SM_R_300X1450" 0.2500 4.0450 "A7" 0.0)
      list("SM_R_300X1450" 1.2500 4.0450 "A8" 0.0)
      list("SM_R_600X1450" 2.4500 4.0450 "A9" 0.0)
      list("SM_R_600X1450" 3.2500 4.0450 "A12" 0.0)
      list("SM_R_600X1450" 3.2500 4.0450 "B1" 0.0)
      list("SM_R_600X1450" 2.4500 4.0450 "B4" 0.0)
      list("SM_R_300X1450" 1.7500 4.0450 "B5" 0.0)
      list("SM_R_300X1450" 0.7500 4.0450 "B6" 0.0)
      list("SM_R_300X1450" -0.7500 4.0450 "B7" 0.0)
      list("SM_R_300X1450" -1.7500 4.0450 "B8" 0.0)
      list("SM_R_600X1450" -2.4500 4.0450 "B9" 0.0)
      list("SM_R_600X1450" -3.2500 4.0450 "B12" 0.0)
      list("TH_O_1000X2100_S600X1700" -4.3200 3.1300 "S1" 0.0)
      list("TH_O_1000X1600_S600X1200" -4.3200 -1.0500 "S1" 0.0)
      list("TH_O_1000X2100_S600X1700" 4.3200 3.1300 "S1" 0.0)
      list("TH_O_1000X1600_S600X1200" 4.3200 -1.0500 "S1" 0.0)
    )
    list(
      list(-4.7000 1.9000 -4.7000 -0.1000)
      list(-4.7000 -2.0000 -4.7000 -3.9000)
      list(-4.7000 -3.9000 4.7000 -3.9000)
      list(4.7000 1.9000 4.7000 -0.1000)
      list(4.7000 -2.0000 4.7000 -3.9000)
    )
    list(-4.9200 -4.0000 4.9200 4.8700)
  )
  ; XTAL_3225_4P | KiCad: Crystal_SMD_3225-4Pin_3.2x2.5mm | LCSC: C70590
  dbxBuildOneFootprint(symDir "XTAL_3225_4P"
    list(
      list("SM_R_1400X1200" -1.1000 -0.8500 "1" 0.0)
      list("SM_R_1400X1200" 1.1000 -0.8500 "2" 0.0)
      list("SM_R_1400X1200" 1.1000 0.8500 "3" 0.0)
      list("SM_R_1400X1200" -1.1000 0.8500 "4" 0.0)
    )
    list(
      list(-2.0000 1.6500 -2.0000 -1.6500)
      list(-2.0000 -1.6500 2.0000 -1.6500)
    )
    list(-2.1000 -1.7500 2.1000 1.7500)
  )
  printf("=== [02] Footprint build complete ===\n")
  t
)
