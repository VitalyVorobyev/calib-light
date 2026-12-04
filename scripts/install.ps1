$ErrorActionPreference = "Stop"

$Repo = "VitalyVorobyev/calib-light"
$Version = if ($env:CALIB_LIGHT_VERSION) { $env:CALIB_LIGHT_VERSION } else { "latest" }
$InstallDir = if ($env:CALIB_LIGHT_INSTALL_DIR) {
    $env:CALIB_LIGHT_INSTALL_DIR
} else {
    Join-Path $env:LOCALAPPDATA "CalibLight\bin"
}

if ($Version -eq "latest") {
    $release = Invoke-RestMethod -Uri "https://api.github.com/repos/$Repo/releases/latest" -Headers @{ "User-Agent" = "calib-light-installer" }
    $Tag = $release.tag_name
} elseif ($Version.StartsWith("v")) {
    $Tag = $Version
} else {
    $Tag = "v$Version"
}

if (-not $Tag) {
    throw "Failed to resolve CalibLight release tag."
}

$Target = "x86_64-pc-windows-msvc"
$Archive = "calib-light-$Tag-$Target.zip"
$BaseUrl = "https://github.com/$Repo/releases/download/$Tag"

$TempDir = Join-Path ([System.IO.Path]::GetTempPath()) ("calib-light-install-" + [System.Guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $TempDir -Force | Out-Null

try {
    $ArchivePath = Join-Path $TempDir $Archive
    $SumsPath = Join-Path $TempDir "SHA256SUMS.txt"

    Write-Host "Downloading CalibLight $Tag ($Target)..."
    Invoke-WebRequest -Uri "$BaseUrl/$Archive" -OutFile $ArchivePath
    Invoke-WebRequest -Uri "$BaseUrl/SHA256SUMS.txt" -OutFile $SumsPath

    $ExpectedLine = Get-Content $SumsPath | Where-Object { $_ -match "\s$([regex]::Escape($Archive))$" } | Select-Object -First 1
    if ($ExpectedLine) {
        $ExpectedSha = ($ExpectedLine -split "\s+")[0].ToLowerInvariant()
        $ActualSha = (Get-FileHash -Path $ArchivePath -Algorithm SHA256).Hash.ToLowerInvariant()
        if ($ExpectedSha -ne $ActualSha) {
            throw "SHA-256 checksum mismatch for $Archive! Expected $ExpectedSha, got $ActualSha"
        }
        Write-Host "Verified SHA-256 checksum."
    }

    New-Item -ItemType Directory -Path $InstallDir -Force | Out-Null
    Expand-Archive -Path $ArchivePath -DestinationPath $TempDir -Force

    Copy-Item (Join-Path $TempDir "calib-light-server.exe") (Join-Path $InstallDir "calib-light-server.exe") -Force
    Copy-Item (Join-Path $TempDir "calib-light.exe") (Join-Path $InstallDir "calib-light.exe") -Force

    # Add to User PATH if missing
    $UserPath = [Environment]::GetEnvironmentVariable("Path", "User")
    $Parts = if ($UserPath) { $UserPath -split ";" } else { @() }
    if ($Parts -notcontains $InstallDir) {
        $NewPath = if ($UserPath) { "$UserPath;$InstallDir" } else { $InstallDir }
        [Environment]::SetEnvironmentVariable("Path", $NewPath, "User")
        Write-Host "Added $InstallDir to User PATH (restart terminal to pick up)."
    }

    # Create Start Menu shortcut for 1-click Studio launch
    try {
        $StartMenuDir = Join-Path $env:APPDATA "Microsoft\Windows\Start Menu\Programs"
        $ShortcutPath = Join-Path $StartMenuDir "CalibLight Studio.lnk"
        $WshShell = New-Object -ComObject WScript.Shell
        $Shortcut = $WshShell.CreateShortcut($ShortcutPath)
        $Shortcut.TargetPath = Join-Path $InstallDir "calib-light-server.exe"
        $Shortcut.Arguments = "--open"
        $Shortcut.WorkingDirectory = $InstallDir
        $Shortcut.Description = "Launch CalibLight Studio"
        $Shortcut.Save()
    } catch {
        # Non-fatal if Start Menu shortcut cannot be created
    }

    Write-Host ""
    Write-Host "Installed CalibLight $Tag to $InstallDir"
    Write-Host "Launch Studio:"
    Write-Host "  `"$InstallDir\calib-light-server.exe`" --open"
}
finally {
    if (Test-Path $TempDir) {
        Remove-Item -Path $TempDir -Recurse -Force -ErrorAction SilentlyContinue
    }
}
