; One-click Allegro PCB Editor Builder for debug_box_g431 (84x42 mm, 4-Layer)
; Run inside Allegro command window:
;   skill load("pcb/skill/build_all.il")
; Or via batch script:
;   2_build_brd_via_skill.bat

procedure(dbxBuildAll()
  let((cwd pcbDir symDir skillDir)
    cwd = getWorkingDir()
    if(isDir(strcat(cwd "/pcb/skill")) then
      pcbDir = strcat(cwd "/pcb")
    else
      if(isDir(strcat(cwd "/skill")) then
        pcbDir = cwd
      else
        pcbDir = strcat(cwd "/..")
      )
    )
    symDir = strcat(pcbDir "/symbols")
    skillDir = strcat(pcbDir "/skill")
    printf("============================================================\n")
    printf("  ADTa-100 Debug Box Allegro Builder\n")
    printf("  pcbDir = %s\n" pcbDir)
    printf("============================================================\n")
    load(strcat(skillDir "/01_build_padstacks.il"))
    load(strcat(skillDir "/02_build_footprints.il"))
    load(strcat(skillDir "/04_import_routes_and_pours.il"))
    load(strcat(skillDir "/03_build_routed_brd.il"))
    dbxBuildPadstacks(symDir)
    dbxBuildFootprints(symDir)
    dbxBuildRoutedBrd(pcbDir)
    printf("============================================================\n")
    printf("  DONE! Output board: %s/debug_box_g431.brd\n" pcbDir)
    printf("============================================================\n")
    t
  )
)

dbxBuildAll()
