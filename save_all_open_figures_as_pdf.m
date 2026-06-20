function saved_files = save_all_open_figures_as_pdf(output_dir)
% SAVE_ALL_OPEN_FIGURES_AS_PDF
% 현재 열려 있는 MATLAB figure를 개별 PDF와 통합 PDF로 저장합니다.
% v2: 절대경로 저장, 폴더 재확인, exportgraphics 실패 시 raster/pdf fallback 적용.

    if nargin < 1 || isempty(output_dir)
        output_dir = 'Task2_Figures_PDF';
    end

    % 상대경로 문제 방지를 위해 절대경로로 변환
    if ~isfolder(output_dir)
        mkdir(output_dir);
    end
    % Java File API는 MATLAB의 현재 작업 디렉토리(pwd)를 따라가지 않으므로 fullfile을 사용
    javaFile = java.io.File(output_dir);
    if ~javaFile.isAbsolute()
        output_dir = char(java.io.File(fullfile(pwd, output_dir)).getCanonicalPath());
    else
        output_dir = char(javaFile.getCanonicalPath());
    end
    if ~isfolder(output_dir)
        mkdir(output_dir);
    end

    figs = findall(groot, 'Type', 'figure');
    if isempty(figs)
        fprintf('[PDF 저장] 저장할 figure가 없습니다.\n');
        saved_files = {};
        return;
    end

    % Figure 번호 기준 정렬
    fig_nums = zeros(numel(figs), 1);
    for i = 1:numel(figs)
        num = figs(i).Number;
        if isempty(num)
            fig_nums(i) = 9999 + i; % 번호가 없는 figure 처리
        else
            fig_nums(i) = num;
        end
    end
    [~, order] = sort(fig_nums, 'ascend');
    figs = figs(order);

    saved_files = cell(numel(figs), 1);
    combined_pdf = fullfile(output_dir, '00_Task2_All_Figures.pdf');
    if exist(combined_pdf, 'file')
        delete(combined_pdf);
    end

    fprintf('\n[PDF 저장] Figure PDF 저장 시작...\n');
    fprintf('저장 폴더: %s\n', output_dir);

    for i = 1:numel(figs)
        fig = figs(i);
        figure(fig);
        drawnow;

        fig_name = get(fig, 'Name');
        if isempty(fig_name)
            fig_name = sprintf('Figure_%d', fig.Number);
        end

        safe_name = sanitize_filename_local(fig_name);
        pdf_file = fullfile(output_dir, sprintf('%02d_%s.pdf', i, safe_name));

        % 혹시 중간에 폴더가 사라졌거나 현재 경로가 바뀐 경우 방지
        if ~isfolder(output_dir)
            mkdir(output_dir);
        end

        set(fig, 'Color', 'w');
        set(fig, 'InvertHardcopy', 'off');
        set(fig, 'PaperPositionMode', 'auto');

        saved_ok = false;

        % 1순위: vector PDF
        try
            exportgraphics(fig, pdf_file, 'ContentType', 'vector', 'BackgroundColor', 'white');
            saved_ok = true;
        catch ME1
            fprintf('  [%02d/%02d] vector 저장 실패 → image 방식 재시도: %s\n', i, numel(figs), ME1.message);
        end

        % 2순위: image PDF. patch/alpha 등 vector 변환 문제 회피
        if ~saved_ok
            try
                exportgraphics(fig, pdf_file, 'ContentType', 'image', 'Resolution', 300, 'BackgroundColor', 'white');
                saved_ok = true;
            catch ME2
                fprintf('  [%02d/%02d] image 저장 실패 → print 방식 재시도: %s\n', i, numel(figs), ME2.message);
            end
        end

        % 3순위: print fallback
        if ~saved_ok
            try
                print(fig, pdf_file, '-dpdf', '-bestfit');
                saved_ok = true;
            catch ME3
                warning('Figure %d 저장 실패: %s', i, ME3.message);
                saved_files{i} = '';
                continue;
            end
        end

        saved_files{i} = pdf_file;
        fprintf('  [%02d/%02d] 저장 완료: %s\n', i, numel(figs), pdf_file);

        % 통합 PDF 저장. vector 실패 시 image로 append 시도
        try
            if i == 1
                exportgraphics(fig, combined_pdf, 'ContentType', 'vector', 'BackgroundColor', 'white');
            else
                exportgraphics(fig, combined_pdf, 'ContentType', 'vector', 'BackgroundColor', 'white', 'Append', true);
            end
        catch
            try
                if i == 1
                    exportgraphics(fig, combined_pdf, 'ContentType', 'image', 'Resolution', 300, 'BackgroundColor', 'white');
                else
                    exportgraphics(fig, combined_pdf, 'ContentType', 'image', 'Resolution', 300, 'BackgroundColor', 'white', 'Append', true);
                end
            catch
                % 통합 PDF 실패는 개별 PDF 저장에 영향 주지 않음
            end
        end
    end

    list_file = fullfile(output_dir, 'PDF_save_list.txt');
    fid = fopen(list_file, 'w');
    if fid > 0
        fprintf(fid, 'Task2 Figure PDF Save List\n');
        fprintf(fid, '==========================\n\n');
        for i = 1:numel(saved_files)
            if ~isempty(saved_files{i})
                fprintf(fid, '%02d. %s\n', i, saved_files{i});
            end
        end
        if exist(combined_pdf, 'file')
            fprintf(fid, '\nCombined PDF: %s\n', combined_pdf);
        end
        fclose(fid);
    end

    if exist(combined_pdf, 'file')
        fprintf('[PDF 저장] 통합 PDF 저장 완료: %s\n', combined_pdf);
    else
        fprintf('[PDF 저장] 통합 PDF는 MATLAB 버전 호환 문제로 생성되지 않았을 수 있습니다. 개별 PDF는 저장되었습니다.\n');
    end
    fprintf('[PDF 저장] 완료. 총 %d개 figure 처리.\n\n', numel(figs));
end

function safe_name = sanitize_filename_local(name_in)
    safe_name = char(name_in);
    safe_name = regexprep(safe_name, '[\\/:*?"<>|]', '_');
    safe_name = strrep(safe_name, '[', '');
    safe_name = strrep(safe_name, ']', '');
    safe_name = regexprep(safe_name, '\s+', ' ');
    safe_name = strtrim(safe_name);
    max_len = 80;
    if length(safe_name) > max_len
        safe_name = safe_name(1:max_len);
    end
    if isempty(safe_name)
        safe_name = 'Figure';
    end
end
