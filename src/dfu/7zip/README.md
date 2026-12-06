The LZMA2 decoder and ARM Thumb branch converter come from Igor Pavlov's
public-domain C sources in [7-Zip 25.01](https://github.com/ip7z/7zip/tree/25.01/C).
The DFU importer supplies the probability workspace and uses the caller's
expanded image buffer as the LZMA dictionary.
