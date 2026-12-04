import csv
from datetime import datetime

# Function to parse the log file and filter data by timestamp
def parse_log_file(log_file, start_time, end_time):
    filtered_data = []

    with open(log_file, 'r') as f:
        reader = csv.reader(f)
        next(reader)  # Skip the header

        for row in reader:
            timestamp_str = row[0]
            timestamp = datetime.strptime(timestamp_str, '%Y-%m-%d %H:%M:%S')

            # Check if timestamp is within the specified range
            if start_time <= timestamp <= end_time:
                sum_3 = float(row[5].replace(' W', ''))
                sum_4 = float(row[6].replace(' W', ''))
                filtered_data.append((sum_3, sum_4))

    return filtered_data

# Function to calculate min, max, and average for the last two columns
def calculate_stats(filtered_data):
    if not filtered_data:
        return None, None, None

    sum_3_values = [row[0] for row in filtered_data]
    sum_4_values = [row[1] for row in filtered_data]

    min_3, max_3 = min(sum_3_values), max(sum_3_values)
    avg_3 = sum(sum_3_values) / len(sum_3_values)

    min_4, max_4 = min(sum_4_values), max(sum_4_values)
    avg_4 = sum(sum_4_values) / len(sum_4_values)

    return (min_3, max_3, avg_3), (min_4, max_4, avg_4)

# Main function
def main():
    log_file = "sensors_log_2024-09-24_15-55-19.txt"
    start_time_str = input('Enter start timestamp (YYYY-MM-DD HH:MM:SS): ')
    end_time_str = input('Enter end timestamp (YYYY-MM-DD HH:MM:SS): ')

    # Parse start and end times
    start_time = datetime.strptime(start_time_str, '%Y-%m-%d %H:%M:%S')
    end_time = datetime.strptime(end_time_str, '%Y-%m-%d %H:%M:%S')

    # Parse the log file and filter data by the timestamp range
    filtered_data = parse_log_file(log_file, start_time, end_time)

    if not filtered_data:
        print("No data found in the specified time range.")
        return

    # Calculate statistics
    sum_3_stats, sum_4_stats = calculate_stats(filtered_data)

    # Display results
    if sum_3_stats and sum_4_stats:
        print(f"Sum 3-40+3-41 (W): Min = {sum_3_stats[0]:.2f}, Max = {sum_3_stats[1]:.2f}, Avg = {sum_3_stats[2]:.2f}")
        print(f"Sum 4-40+4-41 (W): Min = {sum_4_stats[0]:.2f}, Max = {sum_4_stats[1]:.2f}, Avg = {sum_4_stats[2]:.2f}")

if __name__ == '__main__':
    main()

