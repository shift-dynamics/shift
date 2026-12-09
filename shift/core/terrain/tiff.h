#ifndef SHIFT_TERRAIN_TIFF_H_
#define SHIFT_TERRAIN_TIFF_H_

#include <functional>
#include <string>
#include <vector>

namespace shift {
namespace core {
namespace terrain {

/*!
@brief the first channel of a TIFF image of at least 2 x 2 samples: 8, 16 or
32 bit integer or 16, 32 or 64 bit float

The image may be striped or tiled. A tiled image may leave out tiles (a
sparse image, as GDAL writes with SPARSE_OK, of tiles with no bytes): their
samples are missing, as are the samples equal to the GDAL_NODATA value of
the image and NaN samples, and are NaN in samples.
*/
struct TiffImage {
  long width = 0;  //!< columns
  long height = 0; //!< rows
  /*! the samples as stored (integers are not normalized), row major; NaN
   * where missing */
  std::vector<double> samples;
  bool is_float = false;
  int bits = 0; //!< bits per sample
  /*! \brief the largest value of the integer type, 2^bits - 1, by which
   * integer samples are normalized to 0..1; 1 for float samples */
  double Range() const;
};

/*!
@brief reads the samples of a TIFF image (see TiffImage) a block at a time,
the blocks of rows of a striped image or the tiles of a tiled one, so that a
large sparse image is never held whole
*/
class TiffReader {
public:
  TiffReader() = default;
  ~TiffReader();
  TiffReader(const TiffReader&) = delete;
  TiffReader& operator=(const TiffReader&) = delete;

  /*! \brief open the image at path; returns false and sets error if it
   * cannot be read or is not such an image */
  bool Open(const std::string& path, std::string& error);

  /*!
  @brief move to the next reduced resolution image of the file (as GDAL
  writes the overviews of an image, after it), skipping masks; its samples
  are then read with ForEachBlock
  @return false at the end of the file, with error empty, or with error set
  if the next such image cannot be read or is not an image of TiffImage
  */
  bool NextReducedImage(std::string& error);

  /*!
  @brief call block(column, row, width, height, samples) for each block of
  the image with samples, in the order of the file: the samples of the
  block's width by height samples from column, row, row major, NaN where
  missing. The blocks that the file leaves out are not visited.
  @return false, with error set, if a block cannot be read
  */
  bool ForEachBlock(
    const std::function<void(long, long, long, long,
                             const std::vector<double>&)>& block,
    std::string& error);
  /*!
  @brief as ForEachBlock, the samples of every channel: get_channels() of
  each pixel one after the other, pixel by pixel. The channels of the image
  must be stored together (PLANARCONFIG_CONTIG), else it returns false with
  error set.
  */
  bool ForEachPixelBlock(
    const std::function<void(long, long, long, long,
                             const std::vector<double>&)>& block,
    std::string& error);
  /*! \brief the channels (samples per pixel) */
  int get_channels() const {
    return channels_;
  }

  long get_width() const {
    return width_;
  }
  long get_height() const {
    return height_;
  }
  bool is_float() const {
    return is_float_;
  }
  int get_bits() const {
    return bits_;
  }
  /*! \brief whether the image is tiled, not striped */
  bool is_tiled() const {
    return tiled_;
  }

private:
  /*! \brief read the fields of the current image of the file */
  bool ReadImage(std::string& error);
  /*! \brief ForEachBlock, of the first channel or of all */
  bool Blocks(const std::function<void(long, long, long, long,
                                       const std::vector<double>&)>& block,
              bool all, std::string& error);

  void* tiff_ = nullptr; //!< TIFF*
  long width_ = 0;
  long height_ = 0;
  bool is_float_ = false;
  bool is_signed_ = false;
  int bits_ = 0;
  int stride_ = 1; //!< samples per pixel in a block
  int channels_ = 1;
  bool tiled_ = false;
  bool has_nodata_ = false;
  double nodata_ = 0.0;
};

/*! \brief read the image at path whole; returns false and sets error if it
 * cannot be read or is not such an image */
bool ReadTiff(const std::string& path, TiffImage& image, std::string& error);

} // namespace terrain
} // namespace core
} // namespace shift

#endif
