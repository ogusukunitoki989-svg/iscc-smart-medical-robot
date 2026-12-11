#!/bin/bash

cd /home/wheeltec/wheeltec_robot/src/tts_make/launch/

key="ganrao_4"
text="方框4是干扰样本，已剔除方框4任务"
#text="汪汪汪汪汪汪汪汪汪，嗷呜"
echo "=================================================="
echo "正在单独补录 -> 文件名: ${key}.wav | 内容: ${text}"

# 1. 动态生成 launch 文件
cat << TEMPXML > temp_${key}.launch
<?xml version="1.0" encoding="utf-8"?>
<launch>
  <rosparam command="load" file="\$(find tts)/config/tts_params.yaml" />
  <node pkg="tts" type="tts_node" name="tts_node" output="screen">
    <param name="source_path" type="string" value="\$(find tts)"/>
    <param name="tts_text" type="string" value="$text"/>
    <param name="out_name" type="string" value="$key"/>
  </node>
</launch>
TEMPXML

# 2. 启动 roslaunch
roslaunch ./temp_${key}.launch &
LAUNCH_PID=$!

# 3. 强行等待 8 秒（给足本地离线引擎或云端响应时间）
sleep 8

# 4. 关闭节点并彻底释放
kill -INT $LAUNCH_PID
sleep 2

# 5. 安全删除临时文件
rm ./temp_${key}.launch

echo "=================================================="
if [ -f "../audio/${key}.wav" ]; then
    echo "✅ 恭喜！${key}.wav 已经成功生成！"
else
    echo "❌ 仍然未生成，请检查网络连接或 tts_node 节点是否在单机运行时报错。"
fi
