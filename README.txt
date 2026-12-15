




Download TLE file in 2LE format:
curl -o TLE.txt "https://celestrak.org/NORAD/elements/gp.php?CATNR=54048&FORMAT=2LE"
Insert NORAD number (e.g 25544 for ISS), (geostationary example: 54048)





g++ -std=c++17 -O2 -pthread \
    main.cpp sgp4_tracking.cpp conscan.cpp \
    tle_updater.cpp SGP4.cpp \
    -lcurl -o ground_host


Conscan only:
./ground_host scan /dev/ESP_PORT_NAME  [--motors]

maximum power azimuth tracking:
./ground_host step [--motors]
 
TLE tracking only:
./ground_host track 48970

enable motors:
./ground_host track 48970 --motors

Combined:
./ground_host combined 48970 /dev/ESP_PORT_NAME --motors
can also specify both ports:
PICO_PORT=/dev/PICO_PORT_NAME ./ground_host combined 48970 /dev/ttyUSB0 --motors

starts with scan disabled, control with:
scan on 
scan off

make conscan actually do something with:
rf on
or not:
rf off

differential correction:
dc on
dc off (restores original orbit )

ports:
ls /dev/ttyACM* /dev/ttyUSB*
or by id:
ls -l /dev/serial/by-id/

Setup:
Minimum 10 complete conical-scan revolutions before differential correction is attempted
Minimum 60 seconds between the first and last observations
One observation per completed revolution, containing the estimated AZ/EL offset.
Maximum 30 observations retained in the buffer.
