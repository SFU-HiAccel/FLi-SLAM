while true; do
    echo "[$(date)] Starting Vivado execution..."
    
    # Execute the Vivado batch command
    vivado -mode batch -source brute_force_runs_strategy.tcl -log brute_force.log -jou brute_force.jou

    echo "[$(date)] Vivado execution finished. Sleeping for 4  hours..."
    
    # Sleep for 4 hours ( h * 3600 seconds)
    sleep $((4 * 3600))
done
