def file_to_lines(file):
    line_list = []
    with open(file) as f:
        for line in f.readlines():
            line_list.append(line.strip())

    return line_list

if __name__ == "__main__":
    file_to_lines(commands.txt)