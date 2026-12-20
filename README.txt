Download TLE file in 2LE format:
"https://celestrak.org/NORAD/elements/gp.php?CATNR=54048&FORMAT=2LE"
Insert NORAD number (e.g 25544 for ISS)



ESP_PORT_NAME = /dev/ttyUSB0 

Conscan only:
./ground_host scan /dev/ESP_PORT_NAME  [--motors] [--log]

maximum power azimuth tracking:
./ground_host step [--motors]
 
TLE tracking only:
./ground_host track 48970 [--motors] [--log]


Combined:
./ground_host combined 48970 /dev/ESP_PORT_NAME --motors [--log]
starts with scan disabled, control with:
scan on 
scan off

make conscan apply corrections with:
rf on
or not:
rf off

differential correction:
dc on
dc off (restores original orbit )


