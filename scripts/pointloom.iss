; Setup for Pointloom and its Revit 2025 add-in, for the current user (no administrator rights).
; Build from the repository root after `cargo build --release` and `dotnet build addin/Pointloom.Revit -c Release`:
; ISCC /DVersion=x.y.z scripts\pointloom.iss
[Setup]
AppId=Pointloom
AppName=Pointloom
AppVersion={#Version}
AppPublisher=Latinu2020
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
; fixed: the Revit button looks for pointloom.exe here
DefaultDirName={localappdata}\Programs\Pointloom
DisableDirPage=yes
DisableProgramGroupPage=yes
UninstallDisplayIcon={app}\pointloom.exe
SourceDir=..
OutputDir=.
OutputBaseFilename=Pointloom-{#Version}-setup
Compression=lzma2
; never close Revit and lose unsaved work: a locked file is reported instead
CloseApplications=no
SolidCompression=yes

[Components]
Name: "app"; Description: "Pointloom"; Types: full compact custom; Flags: fixed
Name: "revit"; Description: "Revit 2025 buttons"; Types: full

[Files]
Source: "target\release\pointloom.exe"; DestDir: "{app}"; Components: app; Flags: ignoreversion
Source: "LICENSE"; DestDir: "{app}"; Components: app
Source: "THIRD_PARTY.md"; DestDir: "{app}"; Components: app
Source: "addin\Pointloom.addin"; DestDir: "{userappdata}\Autodesk\Revit\Addins\2025"; Components: revit; Flags: ignoreversion
Source: "addin\Pointloom.Revit\bin\Release\net8.0-windows\Pointloom.Revit.dll"; DestDir: "{userappdata}\Autodesk\Revit\Addins\2025\Pointloom"; Components: revit; Flags: ignoreversion

[Icons]
Name: "{userprograms}\Pointloom"; Filename: "{app}\pointloom.exe"
