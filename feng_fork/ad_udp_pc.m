clc; clear; close all;

% 网络配置
fpga_ip = "192.168.1.10";   % FPGA IP
fpga_port = 1234;           % FPGA端口
pc_port = 1234;             % 本地端口

% 发送控制指令
base_cmd = 'START';         %不可调，非'START'，FPGA端不会接收
sampling_number = 8192;     %可调，范围[18 , 16384]
frame_index = 1;            %可调，范围[0 , 65535]


% 创建UDP对象 
u = udpport("datagram", "IPV4", "LocalPort", pc_port);
pause(0.5);

% 清理
%clear u;
%disp("清理u完毕");

send_str = sprintf('%s,%d,%d,', base_cmd, sampling_number, frame_index);
send_data = uint8(send_str);

disp("已发送：" + send_str);
write(u, send_data, fpga_ip, fpga_port);

% 接收参数初始化
total_packets = 0;
received_packets = 0;
packet_data = cell(1, 0);
frame_index_received = 0;
transfer_complete = false;
max_timeout = 5; % 最大超时时间（秒）
start_time = tic;

disp("等待接收数据...");

% 循环接收所有数据包
while ~transfer_complete && toc(start_time) < max_timeout
    % 检查是否有可用数据
    if u.NumDatagramsAvailable > 0
        % 读取一个数据包
        datagram = read(u, 1, "uint8");
       
        if ~isempty(datagram)
            % 获取数据
            raw_data = datagram.Data;
            data_length = length(raw_data);
            
            % 检查数据包长度
            if data_length < 11
                disp("数据包长度不足，跳过");
                continue;
            end
            
            % 解析帧头
            frame_header = char(raw_data(1:4));
            if ~strcmp(frame_header, 'DATA')
                disp("帧头错误，跳过");
                continue;
            end
            
            % 检查帧尾
            frame_tail = char(raw_data(end-2:end));
            if ~strcmp(frame_tail, 'END')
                disp("帧尾错误，跳过");
                continue;
            end
            
            
            % 提取数据部分
            total_packets = double(raw_data(5));
            packet_index = double(raw_data(6));
            frame_index_received = double(raw_data(7))*256 + double(raw_data(8));
            
            % 如果是第一个包，初始化参数
            if received_packets == 0
                packet_data = cell(1, total_packets);
                disp(['总包数: ', num2str(total_packets)]);
                disp(['帧索引: ', num2str(frame_index_received)]);
            end

            data_start = 9;
            data_end = data_length - 3;
            
            if data_end >= data_start
                % 存储数据
                if packet_index  <= total_packets
                    packet_data{packet_index } = raw_data(data_start:data_end);
                    received_packets = received_packets + 1;
                    
                    disp(['收到包 ', num2str(packet_index ), '/', ...
                          num2str(total_packets), ...
                          ' 长度: ', num2str(length(packet_data{packet_index  }))]);
                    
                    % 检查是否接收完成
                    if received_packets == total_packets
                        transfer_complete = true;
                        disp("所有数据包接收完成");
                    end
                else
                    disp(['包序号超出范围: ', num2str(packet_index)]);
                end
            end
        end
    else
        % 没有数据，等待一下
        pause(0.01);
    end
end

% 检查是否超时
if ~transfer_complete
    error('接收超时，未收到完整数据');
end

% 数据处理和解包
disp("开始解包数据...");

% 计算总采样点数
total_samples = sampling_number;
bytes_per_sample = 4;

% 合并所有数据包
all_data = [];
for i = 1:total_packets
    all_data = [all_data , packet_data{i}];
end
data_32 = reshape(all_data, [4, numel(all_data)/4]); %收到的是8位的，reshape为32位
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

N  = 4;             % 滤波器阶数，可调大一些让过渡带更陡
[b, a] = butter(N, Wn, 'high');

x_filter = filtfilt(b, a, complex_data);   % 零相位滤波，推荐

slope = 100e12;
fv = linspace(-fs/2, fs/2, numel(x_filter));
Rv = fv/slope*3e8/2;
y =fftshift( fft(x_filter));
figure; plot(Rv, abs(y));
xlabel('range');
[~, idx] = max(abs(y));

IF = fv(idx);

R = IF/slope*3e8/2


% %保存
%     filename = sprintf('fft_1M.mat');
% 
%     % 保存所有相关数据
%     save(filename, ...
%         'adc_data1', ...        
%         'adc_data2' ...          
%        );           

% 清理
clear u;
disp("清理u完毕");