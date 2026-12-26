target remote :2000
break flapctl.c:294
commands
silent
printf "position  %4d counts   %.3f V\n", R.raw, R.raw * 5.0 / 1023
continue
end
continue
