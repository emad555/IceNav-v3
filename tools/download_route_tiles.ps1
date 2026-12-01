$ErrorActionPreference = 'Stop'

$GpxPath = 'E:\TRK\fake_to_dubai.gpx'
$MapRoot = 'E:\MAP'

if (!(Test-Path $GpxPath)) {
    throw "Missing GPX route: $GpxPath"
}

[xml]$xml = Get-Content $GpxPath
$ns = New-Object System.Xml.XmlNamespaceManager($xml.NameTable)
$ns.AddNamespace('g', 'http://www.topografix.com/GPX/1/0')
$points = $xml.SelectNodes('//g:trkpt', $ns)

function Get-Tile {
    param(
        [double]$Lat,
        [double]$Lon,
        [int]$Z
    )

    $n = [math]::Pow(2, $Z)
    $x = [math]::Floor((($Lon + 180.0) / 360.0) * $n)
    $latRad = $Lat * [math]::PI / 180.0
    $y = [math]::Floor((1.0 - ([math]::Log([math]::Tan($latRad) + 1.0 / [math]::Cos($latRad)) / [math]::PI)) / 2.0 * $n)
    [PSCustomObject]@{ Z = $Z; X = [int]$x; Y = [int]$y }
}

$tiles = @{}
foreach ($p in $points) {
    $lat = [double]$p.lat
    $lon = [double]$p.lon

    foreach ($z in 14, 15) {
        $t = Get-Tile -Lat $lat -Lon $lon -Z $z
        $buffer = if ($z -eq 15) { 1 } else { 0 }

        for ($dx = -$buffer; $dx -le $buffer; $dx++) {
            for ($dy = -$buffer; $dy -le $buffer; $dy++) {
                $x = $t.X + $dx
                $y = $t.Y + $dy
                $tiles[('{0}/{1}/{2}' -f $z, $x, $y)] = [PSCustomObject]@{ Z = $z; X = $x; Y = $y }
            }
        }
    }
}

$client = New-Object System.Net.WebClient
$client.Headers.Add('User-Agent', 'IceNav local prototype tile loader')

$downloaded = 0
$skipped = 0
$failed = 0

foreach ($tile in ($tiles.Values | Sort-Object Z, X, Y)) {
    $dir = Join-Path $MapRoot (Join-Path $tile.Z $tile.X)
    $path = Join-Path $dir ($tile.Y.ToString() + '.png')

    if ((Test-Path $path) -and ((Get-Item $path).Length -gt 1000)) {
        $skipped++
        continue
    }

    New-Item -ItemType Directory -Force -Path $dir | Out-Null
    $url = 'https://tile.openstreetmap.org/{0}/{1}/{2}.png' -f $tile.Z, $tile.X, $tile.Y

    try {
        $tmp = $path + '.tmp'
        $client.DownloadFile($url, $tmp)

        if ((Get-Item $tmp).Length -lt 1000) {
            throw 'downloaded tile is too small'
        }

        Move-Item -LiteralPath $tmp -Destination $path -Force
        $downloaded++

        if (($downloaded % 50) -eq 0) {
            Write-Host "Downloaded $downloaded, skipped $skipped"
        }

        Start-Sleep -Milliseconds 80
    }
    catch {
        $failed++
        Write-Warning "Failed $url : $($_.Exception.Message)"
    }
}

$total = (Get-ChildItem -Path $MapRoot -Recurse -File -Filter *.png | Measure-Object).Count
Write-Host "Needed: $($tiles.Count)"
Write-Host "Downloaded: $downloaded"
Write-Host "Already present: $skipped"
Write-Host "Failed: $failed"
Write-Host "Map tile files now: $total"
