$ErrorActionPreference = 'Stop'
$j2SourceDirectory = $PSScriptRoot
& netconvert --node-files (Join-Path $j2SourceDirectory 'j2.nod.xml') --edge-files (Join-Path $j2SourceDirectory 'j2.edg.xml') --connection-files (Join-Path $j2SourceDirectory 'j2.con.xml') --tllogic-files (Join-Path $j2SourceDirectory 'j2.tll.xml') --output-file (Join-Path $j2SourceDirectory 'j2.net.xml') --offset.disable-normalization true --no-turnarounds true --junctions.corner-detail 5
if ($LASTEXITCODE -ne 0) { throw 'J2 network generation failed.' }
