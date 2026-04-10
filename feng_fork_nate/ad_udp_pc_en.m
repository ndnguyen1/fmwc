clc; clear; close all;

% Network configuration
fpga_ip = "192.168.1.10";   % FPGA IP
fpga_port = 1234;           % FPGA port
pc_port = 1234;             % Local port

% Send control command
base_cmd = 'START';         % Fixed — must be 'START', otherwise FPGA will not accept
sampling_number = 8192;     % Adjustable, range [18 , 16384]
frame_index = 1;            % Adjustable, range [0 , 65535]


% Create UDP object
u = udpport("datagram", "IPV4", "LocalPort", pc_port);
pause(0.5);

% Cleanup
%clear u;
%disp("Cleanup of u complete");

send_str = sprintf('%s,%d,%d,', base_cmd, sampling_number, frame_index);
send_data = uint8(send_str);

disp("Sent: " + send_str);
write(u, send_data, fpga_ip, fpga_port);

% Receive parameter initialization
total_packets = 0;
received_packets = 0;
packet_data = cell(1, 0);
frame_index_received = 0;
transfer_complete = false;
max_timeout = 5; % Max timeout (seconds)
start_time = tic;

disp("Waiting to receive data...");

% Loop to receive all packets
while ~transfer_complete && toc(start_time) < max_timeout
    % Check if data is available
    if u.NumDatagramsAvailable > 0
        % Read one packet
        datagram = read(u, 1, "uint8");

        if ~isempty(datagram)
            % Get data
            raw_data = datagram.Data;
            data_length = length(raw_data);

            % Check packet length
            if data_length < 11
                disp("Packet length insufficient, skipping");
                continue;
            end

            % Parse frame header
            frame_header = char(raw_data(1:4));
            if ~strcmp(frame_header, 'DATA')
                disp("Frame header error, skipping");
                continue;
            end

            % Check frame tail
            frame_tail = char(raw_data(end-2:end));
            if ~strcmp(frame_tail, 'END')
                disp("Frame tail error, skipping");
                continue;
            end


            % Extract data portion
            total_packets = double(raw_data(5));
            packet_index = double(raw_data(6));
            frame_index_received = double(raw_data(7))*256 + double(raw_data(8));

            % If this is the first packet, initialize parameters
            if received_packets == 0
                packet_data = cell(1, total_packets);
                disp(['Total packets: ', num2str(total_packets)]);
                disp(['Frame index: ', num2str(frame_index_received)]);
            end

            data_start = 9;
            data_end = data_length - 3;

            if data_end >= data_start
                % Store data
                if packet_index  <= total_packets
                    packet_data{packet_index } = raw_data(data_start:data_end);
                    received_packets = received_packets + 1;

                    disp(['Received packet ', num2str(packet_index ), '/', ...
                          num2str(total_packets), ...
                          ' length: ', num2str(length(packet_data{packet_index  }))]);

                    % Check if reception is complete
                    if received_packets == total_packets
                        transfer_complete = true;
                        disp("All packets received");
                    end
                else
                    disp(['Packet index out of range: ', num2str(packet_index)]);
                end
            end
        end
    else
        % No data, wait briefly
        pause(0.01);
    end
end

% Check for timeout
if ~transfer_complete
    error('Receive timeout — incomplete data received');
end

% Data processing and unpacking
disp("Starting data unpack...");

% Calculate total sample count
total_samples = sampling_number;
bytes_per_sample = 4;

% Merge all packets
all_data = [];
for i = 1:total_packets
    all_data = [all_data , packet_data{i}];
end
data_32 = reshape(all_data, [4, numel(all_data)/4]); % Received as 8-bit, reshape to 32-bit
bytes = data_32(1,:)*256^3 + data_32(2,:)*256^2 + data_32(3,:)*256 + data_32(4,:);
bytes_str = dec2bin(bytes', 32);

adc_data1 = bin2dec(bytes_str(:, 13:22));
adc_data2 = bin2dec(bytes_str(:, 23:32));

% adc_data1 = adc_data1 -mean(adc_data1);
% adc_data2 = adc_data2 -mean(adc_data2);

for data_pr = 2:numel(adc_data1)-1
    if (adc_data1(data_pr))>600
        adc_data1(data_pr) = (adc_data1(data_pr- 1) + adc_data1(data_pr + 1))/2;
    end
end

figure;
subplot(2,1,1);
plot(adc_data1);
% ylim([500, 520]);

subplot(2,1,2);
plot(adc_data2);
% ylim([500, 520]);

complex_data = 1i*adc_data1 + adc_data2;
fs = 50e6;

fc = 500e3;
Wn = fc / (fs/2);

N  = 4;             % Filter order — increase for steeper transition band
[b, a] = butter(N, Wn, 'high');

x_filter = filtfilt(b, a, complex_data);   % Zero-phase filter, recommended

slope = 100e12;
fv = linspace(-fs/2, fs/2, numel(x_filter));
Rv = fv/slope*3e8/2;
y =fftshift( fft(x_filter));
figure; plot(Rv, abs(y));
xlabel('range');
[~, idx] = max(abs(y));

IF = fv(idx);

R = IF/slope*3e8/2


% % Save
%     filename = sprintf('fft_1M.mat');
%
%     % Save all relevant data
%     save(filename, ...
%         'adc_data1', ...
%         'adc_data2' ...
%        );

% Cleanup
clear u;
disp("Cleanup of u complete");
