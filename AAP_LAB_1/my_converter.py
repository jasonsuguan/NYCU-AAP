import sys
import csv

def convert_to_csv(txt_filename, csv_filename):
    segments = []
    current_net = ""

    try:
        with open(txt_filename, 'r', encoding='utf-8') as f:
            for line in f:
                parts = line.strip().split()
                if not parts:
                    continue
                
                if parts[0] == '.begin':
                    current_net = parts[1]
                elif parts[0] == '.V':
                    # 轉換為: NetID V x y1 y2
                    segments.append(f"{current_net} V {parts[1]} {parts[2]} {parts[3]}")
                elif parts[0] == '.H':
                    # 轉換為: NetID H x1 y x2
                    segments.append(f"{current_net} H {parts[1]} {parts[2]} {parts[3]}")
                    
        # 把所有線段用分號 ";" 串起來
        routing_result = ";".join(segments)

        # 寫入 Kaggle 要的 CSV 格式
        with open(csv_filename, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(["id", "routing_result"])
            writer.writerow([0, routing_result]) # 假設這筆測資 id 是 0

        print(f"✅ 成功！已將 {txt_filename} 轉換為 {csv_filename}！準備好可以上傳 Kaggle 了！")
        
    except FileNotFoundError:
        print(f"❌ 找不到檔案 {txt_filename}，請確認檔名是否正確！")

if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("使用方式: python my_converter.py <輸入的txt檔> <輸出的csv檔>")
    else:
        convert_to_csv(sys.argv[1], sys.argv[2])