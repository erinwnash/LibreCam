; LibreCam Windows installer (NSIS). Packs the staged install tree; build the stage first:
;   cmake --build --preset windows-release
;   cmake --install build/windows-release --config Release --prefix packaging/windows/stage
;   makensis packaging/windows/installer.nsi
; Qt and every other library are DLLs in bin\ (dynamic linking, as the Qt licence needs).
!define APP "LibreCam"
!define VERSION "0.0.1"
Name "${APP} ${VERSION}"
OutFile "LibreCam-${VERSION}-setup.exe"
Icon "..\..\src\app\resources\librecam.ico"
UninstallIcon "..\..\src\app\resources\librecam.ico"
InstallDir "$PROGRAMFILES64\${APP}"
RequestExecutionLevel admin
Unicode true
Page directory
Page instfiles
UninstPage uninstConfirm
UninstPage instfiles

Section "Install"
  SetOutPath "$INSTDIR"
  File /r "stage\*.*"
  CreateDirectory "$SMPROGRAMS\${APP}"
  CreateShortcut "$SMPROGRAMS\${APP}\${APP}.lnk" "$INSTDIR\bin\librecam_gui.exe"
  CreateShortcut "$SMPROGRAMS\${APP}\Third-party notices.lnk" "$INSTDIR\share\doc\librecam\THIRD_PARTY_NOTICES.md"
  CreateShortcut "$SMPROGRAMS\${APP}\User guide.lnk" "$INSTDIR\share\doc\librecam\librecam-user-guide.html"
  WriteUninstaller "$INSTDIR\uninstall.exe"
SectionEnd

Section "Uninstall"
  Delete "$SMPROGRAMS\${APP}\${APP}.lnk"
  Delete "$SMPROGRAMS\${APP}\Third-party notices.lnk"
  Delete "$SMPROGRAMS\${APP}\User guide.lnk"
  RMDir "$SMPROGRAMS\${APP}"
  RMDir /r "$INSTDIR"
SectionEnd
