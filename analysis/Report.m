classdef Report < handle
%REPORT  Minimal A4 PDF writer on top of exportgraphics (no Report Generator needed).
    properties
        file
        fig
        pages = 0
        previewDir = ''     % if set, every page is also saved as PNG here
    end
    methods
        function R = Report(file)
            R.file = file;
        end
        function page(R, heading)
            R.flush();
            R.fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'inches', ...
                'Position', [0 0 8.27 11.69]);
            lightTheme(R.fig);
            if ~isempty(heading)
                annotation(R.fig, 'textbox', [0.06 0.93 0.88 0.05], 'String', heading, ...
                    'EdgeColor', 'none', 'FontSize', 17, 'FontWeight', 'bold', ...
                    'Color', [0.55 0.12 0.12], 'Interpreter', 'none');
                annotation(R.fig, 'line', [0.06 0.94], [0.93 0.93], 'Color', [0.55 0.12 0.12]);
            end
            annotation(R.fig, 'textbox', [0.06 0.01 0.88 0.03], 'String', ...
                sprintf('X525 Quadcopter - Simscape Multibody          page %d', R.pages + 1), ...
                'EdgeColor', 'none', 'FontSize', 8, 'Color', [0.5 0.5 0.5], 'HorizontalAlignment', 'right');
        end
        function text(R, x, y, w, h, s, fs, interp, align)
            annotation(R.fig, 'textbox', [x y w h], 'String', s, 'EdgeColor', 'none', ...
                'FontSize', fs, 'Interpreter', interp, 'HorizontalAlignment', align, ...
                'VerticalAlignment', 'top');
        end
        function para(R, yTop, lines)
            % wrapped prose starting at yTop (normalised), 11 pt
            h = min(0.20, yTop - 0.03);
            annotation(R.fig, 'textbox', [0.07 yTop-h 0.86 h], 'String', lines, ...
                'EdgeColor', 'none', 'FontSize', 11, 'Interpreter', 'none', ...
                'VerticalAlignment', 'top', 'FitBoxToText', 'off');
        end
        function eq(R, y, latex)
            annotation(R.fig, 'textbox', [0.05 y-0.03 0.90 0.06], 'String', latex, ...
                'EdgeColor', 'none', 'FontSize', 14, 'Interpreter', 'latex', ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
        end
        function mono(R, yTop, h, lines)
            % monospace block occupying [yTop-h, yTop]
            annotation(R.fig, 'textbox', [0.06 yTop-h 0.88 h], 'String', lines, ...
                'EdgeColor', 'none', 'FontName', 'Consolas', 'FontSize', 7.5, ...
                'Interpreter', 'none', 'VerticalAlignment', 'top');
        end
        function table(R, yBottom, rows, header)
            % drawn with text in an axes (uitable does not export)
            n = size(rows, 1) + 1; h = 0.026*n;
            nc = size(rows, 2);
            ax = axes(R.fig, 'Position', [0.07 yBottom 0.86 h], 'Visible', 'off');
            xlim(ax, [0 1]); ylim(ax, [0 n]);
            cw = ones(1, nc)/nc; if nc == 2, cw = [0.5 0.5]; elseif nc == 3, cw = [0.5 0.25 0.25]; end
            cx = [0 cumsum(cw)];
            patch(ax, [0 1 1 0], [n-1 n-1 n n], [0.93 0.93 0.95], 'EdgeColor', 'none');
            for c = 1:nc
                text(ax, cx(c) + 0.01, n - 0.5, header{c}, 'FontWeight', 'bold', 'FontSize', 10, 'Interpreter', 'none');
                for r = 1:n-1
                    text(ax, cx(c) + 0.01, n - r - 0.5, rows{r, c}, 'FontSize', 10, 'Interpreter', 'none');
                end
            end
            for r = 0:n
                line(ax, [0 1], [r r], 'Color', [0.8 0.8 0.82]);
            end
        end
        function image(R, x, y, w, h, drawFcn)
            ax = axes(R.fig, 'Position', [x y w h]);
            drawFcn(ax);
        end
        function flush(R)
            if ~isempty(R.fig) && isvalid(R.fig)
                exportgraphics(R.fig, R.file, 'Append', R.pages > 0, 'ContentType', 'image', 'Resolution', 150);
                if ~isempty(R.previewDir)
                    exportgraphics(R.fig, fullfile(R.previewDir, sprintf('page%02d.png', R.pages + 1)), 'Resolution', 70);
                end
                close(R.fig);
                R.pages = R.pages + 1;
            end
        end
        function close(R)
            R.flush();
        end
        function k = n(R)
            k = R.pages;
        end
    end
end
