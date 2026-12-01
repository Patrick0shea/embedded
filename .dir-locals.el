((nil . ((projectile-project-compilation-cmd . "idf.py build")
         (projectile-project-run-cmd . "idf.py flash monitor")
         (projectile-project-test-cmd . "idf.py build")
         (compile-command . "idf.py build")
         (esp/port . "/dev/ttyUSB0")))
 ;; FreeRTOS/driver include paths come from build/compile_commands.json,
 ;; which clangd reads via .clangd (run `idf.py reconfigure` to generate
 ;; it). The --query-driver glob additionally lets clangd probe the Xtensa
 ;; GCC for the toolchain's own system headers (stdio.h, etc.); the glob
 ;; survives Nix store-path changes across flake updates.
 (c-mode . ((eval . (setq-local lsp-clients-clangd-args
                                (append (default-value 'lsp-clients-clangd-args)
                                        '("--query-driver=/nix/store/*/bin/xtensa-esp32-elf-*"))))))
 (c-ts-mode . ((eval . (setq-local lsp-clients-clangd-args
                                   (append (default-value 'lsp-clients-clangd-args)
                                           '("--query-driver=/nix/store/*/bin/xtensa-esp32-elf-*")))))))
