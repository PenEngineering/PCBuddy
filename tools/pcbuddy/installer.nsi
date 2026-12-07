; PCBuddy installer. makensis /DVERSION=x /DSTAGE=<install tree> /DOUTFILE=<exe> installer.nsi
; No file associations: .kicad_* files stay with an installed KiCad.
Unicode true
SetCompressor /SOLID lzma
!include MUI2.nsh

!define UNINSTALL "Software\Microsoft\Windows\CurrentVersion\Uninstall\PCBuddy"

Name "PCBuddy"
OutFile "${OUTFILE}"
InstallDir "$PROGRAMFILES64\PCBuddy"
RequestExecutionLevel admin

!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"

Section
    SetRegView 64
    SetShellVarContext all
    SetOutPath "$INSTDIR"
    File /r "${STAGE}\*"
    WriteUninstaller "$INSTDIR\uninstall.exe"
    SetOutPath "$INSTDIR\bin"
    CreateShortcut "$SMPROGRAMS\PCBuddy.lnk" "$INSTDIR\bin\kicad.exe"
    WriteRegStr HKLM "${UNINSTALL}" "DisplayName" "PCBuddy"
    WriteRegStr HKLM "${UNINSTALL}" "DisplayVersion" "${VERSION}"
    WriteRegStr HKLM "${UNINSTALL}" "DisplayIcon" "$INSTDIR\bin\kicad.exe"
    WriteRegStr HKLM "${UNINSTALL}" "UninstallString" '"$INSTDIR\uninstall.exe"'
SectionEnd

Section "Uninstall"
    SetRegView 64
    SetShellVarContext all
    Delete "$SMPROGRAMS\PCBuddy.lnk"
    DeleteRegKey HKLM "${UNINSTALL}"
    ; Only what the installer created: the user may have picked a folder that holds other things
    RMDir /r "$INSTDIR\bin"
    RMDir /r "$INSTDIR\etc"
    RMDir /r "$INSTDIR\lib"
    RMDir /r "$INSTDIR\share"
    Delete "$INSTDIR\uninstall.exe"
    RMDir "$INSTDIR"
SectionEnd
